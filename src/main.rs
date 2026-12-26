use std::env;

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() <= 1 || args[1] == "--version" || args[1] == "-V" {
        println!("kirch {}", env!("CARGO_PKG_VERSION"));
        return;
    }
    println!("kirch {} — AI-native closed-loop hardware EDA engine", env!("CARGO_PKG_VERSION"));
}
