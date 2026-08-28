{
  description = "no_std MAVLink v1/v2 telemetry message parser and encoder";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
    crane.url = "github:ipetkov/crane";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs =
    {
      self,
      nixpkgs,
      rust-overlay,
      crane,
      flake-utils,
      ...
    }:
    flake-utils.lib.eachDefaultSystem (
      system:
      let
        pkgs = import nixpkgs {
          inherit system;
          overlays = [ rust-overlay.overlays.default ];
        };

        rustToolchain = pkgs.rust-bin.stable."1.98.0".default.override {
          extensions = [
            "rust-src"
            "clippy"
            "rustfmt"
          ];
          targets = [ "thumbv7em-none-eabi" ];
        };

        craneLib = (crane.mkLib pkgs).overrideToolchain rustToolchain;

        # Keep in sync with `rust-version` in the workspace Cargo.toml.
        msrvToolchain = pkgs.rust-bin.stable."1.87.0".default;
        craneLibMsrv = (crane.mkLib pkgs).overrideToolchain msrvToolchain;

        src = craneLib.cleanCargoSource ./.;

        commonArgs = {
          inherit src;
          strictDeps = true;
          pname = "mavwire-workspace";
          version = "0.1.0";
        };

        cargoArtifacts = craneLib.buildDepsOnly commonArgs;

        mavwire-cli = craneLib.buildPackage (
          commonArgs
          // {
            inherit cargoArtifacts;
            pname = "mavwire-cli";
            cargoExtraArgs = "-p mavwire-cli";
          }
        );

        mavwire = craneLib.buildPackage (
          commonArgs
          // {
            inherit cargoArtifacts;
            pname = "mavwire";
            cargoExtraArgs = "-p mavwire";
            doCheck = false;
          }
        );
      in
      {
        packages = {
          default = mavwire-cli;
          inherit mavwire-cli mavwire;
        };

        checks = {
          inherit mavwire-cli mavwire;

          tests = craneLib.cargoTest (commonArgs // { inherit cargoArtifacts; });

          clippy = craneLib.cargoClippy (
            commonArgs
            // {
              inherit cargoArtifacts;
              cargoClippyExtraArgs = "--workspace --all-targets -- -D warnings";
            }
          );

          fmt = craneLib.cargoFmt { inherit src; };

          docs = craneLib.mkCargoDerivation (
            commonArgs
            // {
              inherit cargoArtifacts;
              pnameSuffix = "-docs";
              buildPhaseCargoCommand = "RUSTDOCFLAGS='-D warnings' cargo doc --workspace --no-deps --all-features";
              installPhaseCommand = "mkdir -p $out";
            }
          );

          msrv = craneLibMsrv.cargoTest (
            commonArgs // { cargoArtifacts = craneLibMsrv.buildDepsOnly commonArgs; }
          );

          no-std-verify = craneLib.mkCargoDerivation (
            commonArgs
            // {
              inherit cargoArtifacts;
              pnameSuffix = "-nostd-verify";
              buildPhaseCargoCommand = "cargo build -p mavwire --target thumbv7em-none-eabi";
              installPhaseCommand = "mkdir -p $out";
            }
          );
        };

        devShells.default = pkgs.mkShell {
          inputsFrom = [ mavwire-cli ];
          packages = [
            rustToolchain
            pkgs.rust-analyzer
            pkgs.cargo-outdated
            pkgs.cargo-machete
          ];
        };
      }
    );
}
