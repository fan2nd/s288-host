use dioxus::desktop::{
    self,
    muda::{
        self,
        accelerator::{Accelerator, Code, CMD_OR_CTRL},
        Menu, MenuItem, PredefinedMenuItem as Native, Submenu,
    },
    tao::{event::Event, event_loop::EventLoopBuilder},
    Config, LogicalSize, WindowBuilder, WindowCloseBehaviour, WindowEvent,
};
use dioxus::prelude::*;

const QUIT: &str = "s288-quit";

pub fn config() -> muda::Result<Config> {
    let window = WindowBuilder::new()
        .with_title("S288Host")
        .with_inner_size(LogicalSize::new(1440.0, 900.0));
    // Initialize the platform event loop before constructing native menus.
    let config = Config::new()
        .with_event_loop(EventLoopBuilder::with_user_event().build())
        .with_window(window)
        .with_close_behaviour(WindowCloseBehaviour::LastWindowHides);

    // A native Quit item would terminate the process before the motor can be stopped.
    let application = Submenu::new("S288Host", true);
    #[cfg(target_os = "macos")]
    application.append_items(&[
        &Native::hide(None),
        &Native::hide_others(None),
        &Native::show_all(None),
        &Native::separator(),
    ])?;
    application.append(&MenuItem::with_id(
        QUIT,
        "退出 S288Host",
        true,
        cfg!(target_os = "macos").then(|| Accelerator::new(Some(CMD_OR_CTRL), Code::KeyQ)),
    ))?;
    let edit = Submenu::with_items(
        "编辑",
        true,
        &[
            &Native::undo(None),
            &Native::redo(None),
            &Native::separator(),
            &Native::cut(None),
            &Native::copy(None),
            &Native::paste(None),
            &Native::select_all(None),
        ],
    )?;
    let window = Submenu::with_items(
        "窗口",
        true,
        &[
            &Native::minimize(None),
            &Native::maximize(None),
            &Native::fullscreen(None),
            &Native::close_window(None),
        ],
    )?;
    Ok(config.with_menu(Menu::with_items(&[&application, &edit, &window])?))
}

pub fn use_close_request(mut on_terminate: impl FnMut() + 'static) -> Signal<bool> {
    let mut requested = use_signal(|| false);
    desktop::use_muda_event_handler(move |event| {
        if event.id().0 == QUIT {
            requested.set(true);
        }
    });

    let mut restore = false;
    desktop::use_wry_event_handler(move |event, _target| {
        if matches!(event, Event::LoopDestroyed) {
            // System termination can bypass CloseRequested (e.g. Dock > Quit).
            on_terminate();
        } else if matches!(
            event,
            Event::WindowEvent {
                event: WindowEvent::CloseRequested,
                ..
            }
        ) {
            requested.set(true);
            restore = true;
        } else if restore {
            // Dioxus hides the window after CloseRequested. Keep the UI available
            // for retry or explicit exit while waiting for the stop result.
            restore = false;
            #[cfg(target_os = "macos")]
            {
                use desktop::tao::platform::macos::EventLoopWindowTargetExtMacOS;
                _target.show_application();
            }
            #[cfg(not(target_os = "macos"))]
            desktop::window().set_visible(true);
            desktop::window().set_focus();
        }
    });
    requested
}

pub fn finish_close() {
    desktop::window().close();
}
