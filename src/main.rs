#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

mod control;
mod editor;
mod protocol;
mod serial;
mod ui;
mod window;

fn main() -> dioxus::desktop::muda::Result<()> {
    dioxus::LaunchBuilder::desktop()
        .with_cfg(window::config()?)
        .launch(ui::app);
    Ok(())
}
