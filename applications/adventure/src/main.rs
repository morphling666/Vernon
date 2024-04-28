#[macro_use] extern crate vernon;

use crate::client::Client;

mod client;

pub mod role {
    pub mod warrior;
}

pub mod skill {
    pub mod skill;
}

fn main() {
    let client = Client::new();
    client.run();
    println!("Hello, world!");
}
