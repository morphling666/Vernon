#[macro_use]
extern crate vernon;
use vernon::ui_system::application::App;
use std::sync::{Arc, Mutex};
use crate::client::Client;

mod client;

pub mod role {
    pub mod warrior;
}

pub mod skill {
    pub mod skill;
}

fn main() {
    // let app = Arc::new(Mutex::new(App::new("yxy")));
    // app.lock().unwrap().run();
    let mut client = Client::new("yxy");
    client.run();
    client.close();
}
