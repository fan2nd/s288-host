use crate::control::{Link, Phase, Sample, Snapshot};
use crate::editor::{values, Command, Drafts, Mode, Target, FIELDS};
use crate::protocol::MAX_ID;
use crate::serial::SerialManager;
use crate::window;
use dioxus::prelude::*;
use std::time::Duration;

const STYLE: &str = include_str!("../assets/style.css");

fn decimal(v: f64) -> String {
    format!("{v:.6}")
        .trim_end_matches('0')
        .trim_end_matches('.')
        .to_owned()
}

fn show_error(mut message: Signal<String>, text: String, focus: &str) {
    message.set(text);
    document::eval(&format!("const d=document.getElementById('error'); d.onclose=()=>document.getElementById('{focus}')?.focus(); if(!d.open)d.showModal();"));
}

fn stop_label(phase: Phase, selected: u8) -> String {
    match phase {
        Phase::Scanning(_) => "取消扫描".into(),
        Phase::Unconfirmed(id) => format!("重试停止 ID {id}"),
        Phase::Stopping(id) => format!("正在停止 ID {id}"),
        Phase::Sending(id) | Phase::Running(id) => format!("停止 ID {id}"),
        Phase::Idle => format!("停止 ID {selected}"),
    }
}

fn use_session(serial: &SerialManager, mut port: Signal<String>) -> Signal<Snapshot> {
    let mut view = use_signal(Snapshot::default);
    let reader = serial.clone();
    use_future(move || {
        let reader = reader.clone();
        async move {
            if let Err(e) = reader.refresh() {
                view.write().status = e;
            }
            loop {
                let next = reader.snapshot();
                if next.link == Link::Offline
                    && !next.refreshing
                    && !next.ports.contains(&port.peek())
                {
                    let selected = next.ports.first().cloned().unwrap_or_default();
                    if *port.peek() != selected {
                        port.set(selected);
                    }
                }
                if next != *view.peek() {
                    view.set(next);
                }
                tokio::time::sleep(Duration::from_millis(40)).await;
            }
        }
    });
    view
}

fn use_exit(serial: &SerialManager, view: Signal<Snapshot>) -> Signal<bool> {
    let terminal = serial.clone();
    let closing = window::use_close_request(move || terminal.shutdown());
    let device = serial.clone();
    use_effect(move || {
        if closing() {
            let _ = device.disconnect();
            // 先同步显示 Closing，避免用上一轮离线快照决定是否退出。
            let mut view = view;
            view.set(device.snapshot());
        }
    });
    use_effect(move || {
        if !closing() {
            return;
        }
        let state = view.read();
        if state.link != Link::Offline {
            return;
        }
        if matches!(state.phase, Phase::Unconfirmed(_)) {
            document::eval("document.getElementById('error').close(); const d=document.getElementById('exit'); if(!d.open)d.showModal();");
        } else {
            window::finish_close();
        }
    });
    closing
}

pub fn app() -> Element {
    let serial = use_hook(SerialManager::new);
    let mut port = use_signal(String::new);
    let mut view = use_session(&serial, port);
    let mut closing = use_exit(&serial, view);
    let mut id = use_signal(|| 0u8);
    let mut mode = use_signal(|| Mode::Position);
    let mut basic = use_signal(|| Mode::Position);
    let mut drafts = use_signal(Drafts::new);
    let message = use_signal(String::new);

    use_effect(|| {
        document::eval(
            r#"
            if (!window.s288StopKey) {
                window.s288StopKey = e => {
                    const stop = document.getElementById('stop');
                    if(e.code !== 'Space' || !stop || stop.disabled) return;
                    e.preventDefault();
                    e.stopImmediatePropagation();
                    if(e.type === 'keydown' && !e.repeat) stop.click();
                };
                window.addEventListener('keydown',window.s288StopKey,true);
                window.addEventListener('keyup',window.s288StopKey,true);
            }
        "#,
        );
    });

    let current_target = move || Target {
        port: port(),
        id: id(),
        mode: mode(),
    };
    let target = current_target();
    let draft = drafts.read().get(&target).cloned().unwrap_or_default();
    let current = draft
        .parse(mode())
        .ok()
        .and_then(|s| Command::new(id(), mode(), s).ok());
    let state = view();
    let last = state.sent.get(&(id(), mode())).copied();
    let difference = current.map_or("请检查输入", |c| c.difference(last));
    let preview = current.map(|c| values(c.encoded.values));
    let sent = last.map(|c| values(c.encoded.values));
    let recent = state.samples[id() as usize];
    let online = state.link == Link::Online;
    let offline = state.link == Link::Offline;
    let pending = matches!(state.phase, Phase::Unconfirmed(_));
    let link_text = match state.link {
        Link::Offline => "串口未连接",
        Link::Opening => "正在连接",
        Link::Online => "串口已打开",
        Link::Closing => "正在断开",
    };
    let can_scan = online && state.phase == Phase::Idle;
    let status = match state.phase {
        Phase::Scanning(n) => format!("正在扫描 ID {n} / {MAX_ID}"),
        Phase::Unconfirmed(n) => format!("ID {n} 停止未确认"),
        _ if state.status.is_empty() => "未发送控制".into(),
        _ => state.status.clone(),
    };
    let stop_text = stop_label(state.phase, id());
    let refresh = serial.clone();
    let notifier = serial.clone();
    let update = use_callback(move |(result, focus): (Result<(), String>, &'static str)| {
        view.set(notifier.snapshot());
        if let Err(e) = result {
            show_error(message, e, focus);
        }
    });
    let switcher = serial.clone();
    let change = use_callback(move |(next_id, next_mode): (u8, Mode)| {
        if next_id == id() && next_mode == mode() {
            return;
        }
        update.call((switcher.switch(), "motor"));
        if next_mode != Mode::Mit {
            basic.set(next_mode);
        }
        id.set(next_id);
        mode.set(next_mode);
    });
    let edit = use_callback(move |(i, value): (usize, String)| {
        drafts.write().entry(current_target()).or_default().0[i] = value;
    });
    let stop = serial.clone();
    let link = serial.clone();
    let scan = serial.clone();
    let apply = use_callback(move |()| {
        let draft = drafts
            .read()
            .get(&current_target())
            .cloned()
            .unwrap_or_default();
        match draft.parse(mode()) {
            Err(i) => {
                let field = &FIELDS[i];
                show_error(
                    message,
                    format!(
                        "{}请输入 {} 到 {} 之间的数值。",
                        field.name, field.min, field.max
                    ),
                    &format!("value-{i}"),
                );
            }
            Ok(setpoint) => update.call((serial.apply(id(), mode(), setpoint), "apply")),
        }
    });

    rsx! {
        style { "{STYLE}" }
        header { class:"mast",
            div { class:"brand",
                div { class:"brand-logo", role:"img", aria_label:"宇树科技", dangerous_inner_html: include_str!("../assets/unitree.svg") }
                strong { "S288" } span { "伺服控制台" }
            }
            div { class:"session",
                span { class:if online {"state online"} else {"state"}, "{link_text}" }
                span { class:if pending {"activity alert"} else {"activity"}, role:"status", title:"{status}", "{status}" }
                button { id:"stop", class:"stop", disabled:!state.can_stop(),
                    onclick:move |_|update.call((stop.stop(id()),"stop")),
                    "■ {stop_text}" kbd { "空格" }
                }
            }
        }
        main {
            section { class:"linkbar",
                label { r#for:"port", "串口" }
                select { id:"port", disabled:!offline || state.refreshing, value:"{port()}", onchange:move |e|port.set(e.value()),
                    if state.ports.is_empty() { option { value:"", "未发现串口" } }
                    for p in &state.ports { option { value:"{p}", "{p}" } }
                }
                button { id:"refresh", disabled:!offline || state.refreshing, title:"断开后可刷新本机串口列表",
                    onclick:move |_|update.call((refresh.refresh(),"refresh")), "刷新串口" }
                button { id:"connect", class:if online {""} else {"primary"},
                    disabled:(!online && !offline) || state.refreshing || closing(),
                    onclick:move |_| {
                        let result = if online { link.disconnect() } else { link.connect(&port()) };
                        update.call((result,"port"));
                    },
                    if online {"断开连接"} else {"连接串口"}
                }
                small { class:"baud", "6 Mbps · 8N1" }
                div { class:"scan",
                    button { id:"scan", disabled:!can_scan, onclick:move |_|update.call((scan.scan(),"scan")), "扫描电机" }
                    small { "向 ID 0–14 发零力矩、零增益指令" br {} "可能解除保持力" }
                }
            }
            if let Phase::Unconfirmed(n) = state.phase {
                div { class:"notice", role:"alert",
                    strong { "ID {n} 停止未确认" }
                    span { "{state.status}。请核对原设备，在 {state.pending_port.as_deref().unwrap_or_default()} 重试停止。" }
                }
            } else if offline && !state.status.is_empty() && state.status != "已断开串口" {
                div { class:"notice", role:"alert", "{state.status}" }
            }
            div { class:"workspace",
                section { class:"panel control",
                    div { class:"control-head",
                        h1 { "运动控制" }
                        div { class:"tabs", role:"group", aria_label:"控制逻辑",
                            for (label,next,active) in [("常规控制",basic(),mode()!=Mode::Mit),("MIT 控制",Mode::Mit,mode()==Mode::Mit)] {
                                button { aria_pressed:"{active}", onclick:move |_|change.call((id(),next)), "{label}" }
                            }
                        }
                    }
                    div { class:"setup",
                        label { r#for:"motor","电机 ID" }
                        select { id:"motor", value:"{id()}", onchange:move |e|if let Ok(v)=e.value().parse::<u8>(){
                            if v<=MAX_ID { change.call((v,mode())); }
                        },
                            for n in 0..=MAX_ID {
                                option { value:"{n}", if state.discovered[n as usize] {"{n} · 已应答"} else {"{n}"} }
                            }
                        }
                        if mode()!=Mode::Mit {
                            div { class:"segments", role:"group", aria_label:"常规控制模式",
                                for m in [Mode::Position,Mode::Velocity,Mode::Torque] {
                                    button { aria_pressed:"{mode()==m}", onclick:move |_|change.call((id(),m)), "{m.label()}" }
                                }
                            }
                        }
                    }
                    div { class:"fields",
                        div { class:"columns",
                            span { "控制参数" } span { class:"span-range", "调节范围" }
                            span { "编辑值" } span { "协议值" } span { "上次发送" }
                        }
                        for &i in mode().fields() {
                            {
                                let field = &FIELDS[i];
                                let text = &draft.0[i];
                                let input = field.parse(text);
                                let value = input.unwrap_or(0.);
                                let zero = value != 0. && preview.is_some_and(|v|v[i] == 0.);
                                let encoded = preview.map_or("—".into(),|v|decimal(v[i]));
                                let previous = sent.map_or("—".into(),|v|decimal(v[i]));
                                rsx! {
                                    div { class:"field", key:"{i}",
                                        label { r#for:"value-{i}", "{field.name}" small { "{field.unit}" } }
                                        div { class:"range",
                                            input {
                                                class:"slider", r#type:"range", aria_label:"{field.name} {field.unit}",
                                                min:"{field.min}", max:"{field.max}", step:"any", value:"{value}",
                                                oninput:move |e| if let Some(v) = FIELDS[i].parse(&e.value()) {
                                                    let step = FIELDS[i].step;
                                                    edit.call((i,decimal((v/step).round()*step)));
                                                }
                                            }
                                            div { class:"limits", span {"{field.min}"} span {"{field.max}"} }
                                        }
                                        div { class:"edit",
                                            input { id:"value-{i}", r#type:"text", inputmode:"decimal", autocomplete:"off",
                                                title:"{field.min} 至 {field.max} {field.unit}", aria_invalid:"{input.is_none()}",
                                                value:"{text}", oninput:move |e|edit.call((i,e.value())) }
                                            if input.is_none() { small { class:"alert", "{field.min} 至 {field.max}" } }
                                        }
                                        span { class:if zero {"number alert"} else {"number"},
                                            if zero { "将归零" } else { "{encoded}" }
                                        }
                                        span { class:"number previous", "{previous}" }
                                    }
                                }
                            }
                        }
                    }
                    footer {
                        button { class:"primary", id:"apply", disabled:!state.can_apply(id()) || closing(),
                            onclick:move |_|apply.call(()), "应用控制" }
                        small { role:"status", "{difference}" }
                    }
                }
                FeedbackPanel { selected:id(), sample:recent, online, count:state.count, pending: state.phase==Phase::Unconfirmed(id()),
                    issue: state.issue(id()).map(str::to_owned) }
            }
        }
        dialog { id:"error", aria_labelledby:"error-heading",
            h2 { id:"error-heading","操作未完成" } p {"{message()}"} div { class:"dialog-actions",
                button { class:"primary",autofocus:true,onclick:move |_| { document::eval("document.getElementById('error').close()"); },"确认"}
            }
        }
        dialog { id:"exit", aria_labelledby:"exit-heading", onkeydown:move |e|if e.key()==Key::Escape {closing.set(false);},
            h2 { id:"exit-heading", "停止未确认" }
            p { "{status}。请核对设备，退出后将无法在本次会话中重试停止。" }
            div { class:"dialog-actions",
                button { class:"stop",onclick:move |_|window::finish_close(),"仍然退出" }
                button { class:"primary",autofocus:true,onclick:move |_| {
                    closing.set(false);
                    document::eval("document.getElementById('exit').close()");
                },"返回重试" }
            }
        }
    }
}

#[component]
fn FeedbackPanel(
    selected: u8,
    sample: Option<Sample>,
    online: bool,
    count: u64,
    pending: bool,
    issue: Option<String>,
) -> Element {
    let mut tick = use_signal(|| ());
    use_future(move || async move {
        loop {
            tokio::time::sleep(Duration::from_millis(200)).await;
            tick.set(());
        }
    });
    let age = sample.map(|s| {
        let _ = tick.read();
        s.at.elapsed()
    });
    let stale = age.is_some_and(|a| a >= Duration::from_secs(2));
    let label = match (online, age) {
        (false, _) => "未连接".to_string(),
        (_, None) if pending => "反馈中断".to_string(),
        (_, None) => "尚无反馈".to_string(),
        (_, Some(t)) if stale => format!("已过期 · {} 秒前", t.as_secs()),
        (_, Some(t)) => format!("{} ms 前", t.as_millis()),
    };
    let last = sample.map(|s| s.feedback);
    let fb = last.filter(|_| !stale && online);
    let measurements = [
        (
            "输出位置",
            "°",
            fb.map(|f| format!("{:+.1}", f.position.to_degrees())),
        ),
        (
            "输出速度",
            "°/s",
            fb.map(|f| format!("{:+.1}", f.speed.to_degrees())),
        ),
        ("输出力矩", "N·m", fb.map(|f| format!("{:+.2}", f.torque))),
    ];
    let health = [
        (
            "工作模式",
            fb.map(|f| match f.mode {
                0 => "锁定".into(),
                1 => "FOC 闭环".into(),
                n => format!("未知 ({n})"),
            }),
        ),
        (
            "超时保护",
            fb.map(|f| if f.timeout { "已触发" } else { "未触发" }.into()),
        ),
        ("壳体温度", fb.map(|f| format!("{} °C", f.temp))),
        ("母线电压", fb.map(|f| format!("{:.1} V", f.voltage))),
        (
            "设备故障",
            fb.map(|f| {
                if f.error == 0 {
                    "无".into()
                } else {
                    format!("0x{:08X}", f.error)
                }
            }),
        ),
        (
            "设备警告",
            fb.map(|f| {
                if f.warning == 0 {
                    "无".into()
                } else {
                    format!("0x{:02X}", f.warning)
                }
            }),
        ),
    ];
    rsx! {
        section { class:"panel feedback",
            div { class:"heading", h2 { "设备反馈" } small { "ID {selected} · {label}" } }
            if let Some(reason) = issue.filter(|_|online) {
                p { class:"alert", "上次状态 · {reason}。请处理后重新核对。" }
            }
            for (name,unit,value) in measurements {
                div { class:"reading", span {"{name}"} div { strong {"{value.as_deref().unwrap_or(\"—\")}"} small {"{unit}"} } }
            }
            h3 { "设备状态" }
            dl { for (name,value) in health { div {dt {"{name}"} dd {"{value.as_deref().unwrap_or(\"—\")}"} } } }
            div { class:"frames", span {"本次连接有效反馈帧"} strong {"{count}"} }
        }
    }
}
