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

        rustToolchain = pkgs.rust-bin.stable."1.101.0".default.override {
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

        # cleanCargoSource only keeps Rust/Cargo-relevant files; the FFI
        # crate also needs its checked-in header, cbindgen config, and C
        # smoke test present for the header-diff and ffi-smoke-test checks.
        src = pkgs.lib.fileset.toSource {
          root = ./.;
          fileset = pkgs.lib.fileset.unions [
            (craneLib.fileset.commonCargoSources ./.)
            ./crates/mavwire-ffi/include
            ./crates/mavwire-ffi/cbindgen.toml
            ./crates/mavwire-ffi/tests
          ];
        };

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

        mavwire-ffi = craneLib.buildPackage (
          commonArgs
          // {
            inherit cargoArtifacts;
            pname = "mavwire-ffi";
            cargoExtraArgs = "-p mavwire-ffi";
            doCheck = false;
            postInstall = ''
              mkdir -p $out/include
              cp crates/mavwire-ffi/include/mavwire.h $out/include/
            '';
          }
        );
      in
      {
        packages = {
          default = mavwire-cli;
          inherit mavwire-cli mavwire mavwire-ffi;
        };

        checks = {
          inherit mavwire-cli mavwire mavwire-ffi;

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

          # Regenerates the C header with the pinned cbindgen version and
          # fails if it differs from the checked-in
          # crates/mavwire-ffi/include/mavwire.h, catching drift between
          # the Rust FFI surface and the committed header (mirrors
          # rustls-ffi's CI check).
          header-diff = craneLib.mkCargoDerivation (
            commonArgs
            // {
              inherit cargoArtifacts;
              pnameSuffix = "-header-diff";
              nativeBuildInputs = [ pkgs.rust-cbindgen ];
              buildPhaseCargoCommand = ''
                cbindgen --config crates/mavwire-ffi/cbindgen.toml --crate mavwire-ffi --output generated-mavwire.h
                diff -u crates/mavwire-ffi/include/mavwire.h generated-mavwire.h
              '';
              installPhaseCommand = "mkdir -p $out";
            }
          );

          # Builds the FFI staticlib, compiles crates/mavwire-ffi/tests/smoke.c
          # against the committed header and links it statically, then runs
          # it. Proves the header and the compiled library agree with each
          # other (ABI-compatible) and that decoding actually produces
          # correct field values from C, not just that it links.
          ffi-smoke-test = craneLib.mkCargoDerivation (
            commonArgs
            // {
              inherit cargoArtifacts;
              pnameSuffix = "-ffi-smoke-test";
              buildPhaseCargoCommand = ''
                cargo build -p mavwire-ffi --release
                $CC -Wall -Wextra -Werror -o ffi_smoke \
                  crates/mavwire-ffi/tests/smoke.c \
                  -I crates/mavwire-ffi/include \
                  target/release/libmavwire_ffi.a \
                  -lpthread -ldl -lm
                ./ffi_smoke
              '';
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

        # builds the browser demo (demo/build.sh)
        devShells.demo = pkgs.mkShell {
          packages = [
            (pkgs.rust-bin.stable."1.101.0".default.override { targets = [ "wasm32-unknown-unknown" ]; })
          ];
        };

        # cargo fuzz needs nightly for sanitizer flags
        devShells.fuzz = pkgs.mkShell {
          packages = [
            (pkgs.rust-bin.nightly.latest.default.override { extensions = [ "rust-src" ]; })
            pkgs.cargo-fuzz
          ];
        };
      }
    );
}
