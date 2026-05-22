/// UPS RS232 CLI 测试工具
///
/// 通过 TCP 连接 ZLAN RS232-to-TCP 串口服务器，测试 UPS 通讯协议。
///
/// 命令字符:
///   Y  查询 UPS 状态 (返回 8 字节)
///   I  读取制造商信息 (返回 26 字节)
///   T  UPS 自检一分钟
///   U  模拟市电故障 / 取消自检
///   S  一分钟后关机
///   A  蜂鸣器响一下
///   K  两秒后关机
///   O  UPS 重开机
///   M  禁电池低压关机
///   D  电池校正

use std::io::{self, BufRead, Write};
use std::time::Duration;

use anyhow::{anyhow, bail, Context, Result};
use chrono::Local;
use clap::Parser;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

#[derive(Parser, Debug)]
#[command(name = "ups", about = "UPS RS232 协议测试工具 (via TCP/ZLAN)")]
struct Cli {
    /// UPS TCP 地址，格式: host:port (例如 192.168.100.213:4196)
    #[arg(short, long, default_value = "192.168.100.213:4196")]
    addr: String,

    /// 连接超时时间 (秒)
    #[arg(long, default_value_t = 5)]
    timeout: u64,

    /// 读取超时时间 (秒)
    #[arg(long, default_value_t = 3)]
    read_timeout: u64,

    /// 输入电压系数 (raw byte × factor = 电压 V)
    #[arg(long, default_value_t = 0.65)]
    input_factor: f32,

    /// 输出电压系数
    #[arg(long, default_value_t = 0.65)]
    output_factor: f32,

    /// 电池电压系数
    #[arg(long, default_value_t = 0.1)]
    battery_factor: f32,

    /// 频率系数 (通常 1.0)
    #[arg(long, default_value_t = 1.0)]
    freq_factor: f32,

    /// 直接执行单个命令后退出 (Y/I/T/U/S/A/K/O/M/D)
    #[arg(short, long)]
    cmd: Option<char>,

    /// 循环轮询 Y 命令，间隔秒数 (0 = 禁用)
    #[arg(long, default_value_t = 0)]
    poll: u64,

    /// 打印原始字节 (调试用)
    #[arg(long)]
    raw: bool,
}

struct Config {
    input_factor: f32,
    output_factor: f32,
    battery_factor: f32,
    freq_factor: f32,
    show_raw: bool,
    read_timeout: Duration,
}

struct UpsConn {
    stream: TcpStream,
}

impl UpsConn {
    async fn new(addr: &str, connect_timeout: Duration) -> Result<Self> {
        let stream = tokio::time::timeout(connect_timeout, TcpStream::connect(addr))
            .await
            .map_err(|_| anyhow!("连接超时: {}", addr))?
            .with_context(|| format!("无法连接到 {}", addr))?;
        // 禁用 Nagle 算法，确保单字节命令立即发出
        stream.set_nodelay(true)?;
        println!("  已连接: {}", addr);
        Ok(Self { stream })
    }

    async fn send_byte(&mut self, b: u8) -> Result<()> {
        self.stream
            .write_all(&[b])
            .await
            .context("发送命令失败")?;
        Ok(())
    }

    async fn read_exact(&mut self, n: usize, timeout: Duration) -> Result<Vec<u8>> {
        let mut buf = vec![0u8; n];
        tokio::time::timeout(timeout, self.stream.read_exact(&mut buf))
            .await
            .map_err(|_| anyhow!("读取超时 (等待 {} 字节)", n))??;
        Ok(buf)
    }
}

// ──────────────────────────────────────────────
//  解析 Y 命令响应 (8 字节)
// ──────────────────────────────────────────────
fn parse_and_print_status(raw: &[u8], cfg: &Config) -> Result<()> {
    if raw.len() != 8 {
        bail!("响应长度错误: 期望 8 字节, 收到 {}", raw.len());
    }

    if cfg.show_raw {
        print!("  RAW: ");
        for b in raw {
            print!("{:02X} ", b);
        }
        println!();
    }

    if raw[7] != 0x0D {
        bail!("响应尾字节错误: 期望 0x0D, 收到 0x{:02X}", raw[7]);
    }

    let flags = raw[0];
    let battery_inverter = flags & 0x80 != 0;
    let batt_low = flags & 0x40 != 0;
    let buzzer_muted = flags & 0x20 != 0;
    let short_circuit = flags & 0x10 != 0;
    let self_test = flags & 0x08 != 0;
    let temp_high = flags & 0x04 != 0;
    let shutdown = flags & 0x02 != 0;
    let overload = flags & 0x01 != 0;

    let input_v = raw[1] as f32 * cfg.input_factor;
    let output_v = raw[2] as f32 * cfg.output_factor;
    let batt_pct = raw[3];
    let load_pct = raw[4];
    let batt_v = raw[5] as f32 * cfg.battery_factor;
    let freq = raw[6] as f32 * cfg.freq_factor;

    let now = Local::now().format("%H:%M:%S").to_string();
    println!();
    println!("╔══════════════════════════════════════╗");
    println!("║      UPS 状态  {}               ║", now);
    println!("╠══════════════════════════════════════╣");
    println!("║  状态字节  0x{:02X}  (flags)              ║", flags);
    println!("╠══════════════════════════════════════╣");
    println!("║  电源模式: {:<26} ║", if battery_inverter { "电池逆变模式 ⚡" } else { "市电正常 ✓" });
    println!("║  电池状态: {:<26} ║", if batt_low { "电池电压低 ⚠" } else { "电池正常 ✓" });
    println!("╠══════════════════════════════════════╣");
    println!("║  输入电压:   {:>6.1} V  (raw={})         ║", input_v, raw[1]);
    println!("║  输出电压:   {:>6.1} V  (raw={})         ║", output_v, raw[2]);
    println!("║  电池电量:   {:>6} %%                    ║", batt_pct);
    println!("║  负载率:     {:>6} %%                    ║", load_pct);
    println!("║  电池电压:   {:>6.2} V  (raw={})         ║", batt_v, raw[5]);
    println!("║  频率:       {:>6.1} Hz (raw={})         ║", freq, raw[6]);
    println!("╠══════════════════════════════════════╣");
    println!("║  标志位详情:                          ║");
    println!("║  [b7] 电池逆变  : {}                   ║", flag_str(battery_inverter));
    println!("║  [b6] 电池低压  : {}                   ║", flag_str(batt_low));
    println!("║  [b5] 蜂鸣禁鸣  : {}                   ║", flag_str(buzzer_muted));
    println!("║  [b4] 短路故障  : {}                   ║", flag_str(short_circuit));
    println!("║  [b3] 自检中    : {}                   ║", flag_str(self_test));
    println!("║  [b2] 温度高    : {}                   ║", flag_str(temp_high));
    println!("║  [b1] 关机      : {}                   ║", flag_str(shutdown));
    println!("║  [b0] 过载      : {}                   ║", flag_str(overload));
    println!("╚══════════════════════════════════════╝");

    // 告警摘要
    let mut alerts: Vec<&str> = Vec::new();
    if battery_inverter { alerts.push("电池逆变模式"); }
    if batt_low { alerts.push("电池电压低"); }
    if short_circuit { alerts.push("短路故障"); }
    if temp_high { alerts.push("温度高"); }
    if shutdown { alerts.push("UPS关机中"); }
    if overload { alerts.push("过载"); }

    if alerts.is_empty() {
        println!("  [状态] 正常");
    } else {
        println!("  [告警] {}", alerts.join(" | "));
    }

    Ok(())
}

fn flag_str(v: bool) -> &'static str {
    if v { "YES ⚠" } else { "no " }
}

// ──────────────────────────────────────────────
//  执行命令
// ──────────────────────────────────────────────
async fn run_command(conn: &mut UpsConn, cmd: char, cfg: &Config) -> Result<()> {
    let cmd_upper = cmd.to_ascii_uppercase();
    println!("  >> 发送命令: '{}'", cmd_upper);

    match cmd_upper {
        'Y' => {
            conn.send_byte(b'Y').await?;
            let raw = conn.read_exact(8, cfg.read_timeout).await?;
            parse_and_print_status(&raw, cfg)?;
        }
        'I' => {
            conn.send_byte(b'I').await?;
            let raw = conn.read_exact(26, cfg.read_timeout).await?;
            if cfg.show_raw {
                print!("  RAW: ");
                for b in &raw {
                    print!("{:02X} ", b);
                }
                println!();
            }
            let info = String::from_utf8_lossy(&raw)
                .trim_matches(char::from(0))
                .trim()
                .to_string();
            println!("  制造商信息: {}", if info.is_empty() { "(空)".to_string() } else { info });
        }
        'T' => {
            conn.send_byte(b'T').await?;
            println!("  UPS 自检命令已发送 (1分钟自检)");
        }
        'U' => {
            conn.send_byte(b'U').await?;
            println!("  模拟市电故障 / 取消自检 已发送");
        }
        'S' => {
            println!("  ⚠ 警告: 一分钟后关机命令");
            print!("  确认执行? [y/N]: ");
            io::stdout().flush()?;
            let mut input = String::new();
            io::stdin().lock().read_line(&mut input)?;
            if input.trim().eq_ignore_ascii_case("y") {
                conn.send_byte(b'S').await?;
                println!("  关机命令已发送");
            } else {
                println!("  已取消");
            }
        }
        'A' => {
            conn.send_byte(b'A').await?;
            println!("  蜂鸣器命令已发送");
        }
        'K' => {
            println!("  ⚠ 警告: 两秒后立即关机命令");
            print!("  确认执行? [y/N]: ");
            io::stdout().flush()?;
            let mut input = String::new();
            io::stdin().lock().read_line(&mut input)?;
            if input.trim().eq_ignore_ascii_case("y") {
                conn.send_byte(b'K').await?;
                println!("  立即关机命令已发送");
            } else {
                println!("  已取消");
            }
        }
        'O' => {
            println!("  ⚠ 警告: UPS 重开机命令");
            print!("  确认执行? [y/N]: ");
            io::stdout().flush()?;
            let mut input = String::new();
            io::stdin().lock().read_line(&mut input)?;
            if input.trim().eq_ignore_ascii_case("y") {
                conn.send_byte(b'O').await?;
                println!("  重开机命令已发送");
            } else {
                println!("  已取消");
            }
        }
        'M' => {
            conn.send_byte(b'M').await?;
            println!("  禁电池低压关机命令已发送");
        }
        'D' => {
            println!("  ⚠ 警告: 电池校正命令");
            print!("  确认执行? [y/N]: ");
            io::stdout().flush()?;
            let mut input = String::new();
            io::stdin().lock().read_line(&mut input)?;
            if input.trim().eq_ignore_ascii_case("y") {
                conn.send_byte(b'D').await?;
                println!("  电池校正命令已发送");
            } else {
                println!("  已取消");
            }
        }
        _ => {
            println!("  未知命令: '{}'. 可用命令: Y I T U S A K O M D", cmd_upper);
        }
    }

    Ok(())
}

fn print_help() {
    println!("  可用命令:");
    println!("    Y  查询 UPS 状态");
    println!("    I  读取制造商信息 (26 字节)");
    println!("    T  UPS 自检一分钟");
    println!("    U  模拟市电故障 / 取消自检");
    println!("    S  ⚠ 一分钟后关机");
    println!("    A  蜂鸣器响一下");
    println!("    K  ⚠ 两秒后立即关机");
    println!("    O  ⚠ UPS 重开机");
    println!("    M  禁电池低压关机");
    println!("    D  ⚠ 电池校正");
    println!("    ?  显示此帮助");
    println!("    q  退出");
}

// ──────────────────────────────────────────────
//  主入口
// ──────────────────────────────────────────────
#[tokio::main]
async fn main() -> Result<()> {
    let cli = Cli::parse();

    println!("UPS CLI 测试工具");
    println!("  地址      : {}", cli.addr);
    println!("  连接超时  : {}s", cli.timeout);
    println!("  读取超时  : {}s", cli.read_timeout);
    println!("  输入因子  : {}", cli.input_factor);
    println!("  输出因子  : {}", cli.output_factor);
    println!("  电池因子  : {}", cli.battery_factor);
    println!("  频率因子  : {}", cli.freq_factor);

    let cfg = Config {
        input_factor: cli.input_factor,
        output_factor: cli.output_factor,
        battery_factor: cli.battery_factor,
        freq_factor: cli.freq_factor,
        show_raw: cli.raw,
        read_timeout: Duration::from_secs(cli.read_timeout),
    };

    let connect_timeout = Duration::from_secs(cli.timeout);

    // ── 单命令模式 ──────────────────────────────
    if let Some(cmd) = cli.cmd {
        let mut conn = UpsConn::new(&cli.addr, connect_timeout).await?;
        run_command(&mut conn, cmd, &cfg).await?;
        return Ok(());
    }

    // ── 轮询模式 ────────────────────────────────
    if cli.poll > 0 {
        println!("  轮询间隔  : {}s  (Ctrl+C 退出)", cli.poll);
        let interval = Duration::from_secs(cli.poll);
        let mut conn = UpsConn::new(&cli.addr, connect_timeout).await?;
        loop {
            match run_command(&mut conn, 'Y', &cfg).await {
                Ok(_) => {}
                Err(e) => {
                    eprintln!("  [错误] {}  — 尝试重连...", e);
                    tokio::time::sleep(Duration::from_secs(2)).await;
                    match UpsConn::new(&cli.addr, connect_timeout).await {
                        Ok(c) => conn = c,
                        Err(e2) => eprintln!("  [重连失败] {}", e2),
                    }
                }
            }
            tokio::time::sleep(interval).await;
        }
    }

    // ── 交互 REPL 模式 ──────────────────────────
    println!();
    println!("  交互模式 — 输入命令字母后回车 (? 帮助, q 退出)");
    print_help();

    let mut conn = UpsConn::new(&cli.addr, connect_timeout).await?;

    loop {
        println!();
        print!("ups> ");
        io::stdout().flush()?;

        let mut line = String::new();
        if io::stdin().lock().read_line(&mut line)? == 0 {
            // EOF
            break;
        }

        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }

        let first = trimmed.chars().next().unwrap();

        match first.to_ascii_lowercase() {
            'q' => {
                println!("  退出");
                break;
            }
            '?' | 'h' => {
                print_help();
            }
            _ => {
                match run_command(&mut conn, first, &cfg).await {
                    Ok(_) => {}
                    Err(e) => {
                        eprintln!("  [错误] {}  — 尝试重连...", e);
                        tokio::time::sleep(Duration::from_secs(1)).await;
                        match UpsConn::new(&cli.addr, connect_timeout).await {
                            Ok(c) => {
                                conn = c;
                                println!("  重连成功，请重试命令");
                            }
                            Err(e2) => eprintln!("  [重连失败] {}", e2),
                        }
                    }
                }
            }
        }
    }

    Ok(())
}
