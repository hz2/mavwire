use clap::Parser;

#[derive(Parser)]
#[command(version, about = "Decode MAVLink v1/v2 telemetry streams")]
struct Args {}

fn main() {
    let _args = Args::parse();
}
