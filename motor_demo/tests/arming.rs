//! The hold on `control` (SRV-118): driving needs it, and when it ends the device ramps the motor down.
//!
//! Device and hosts run on the test's paused clock over simulated UDP, so every time here is the test's own: a sleep
//! only moves that clock, and the plant is stepped by it. The one test of the CLI binary runs on real time and waits
//! for states, not for spans.

use std::future::Future;
use std::time::Duration;

use motor_demo::client::MotorDemo;
use motor_demo::device::{self, Medium, Options};
use motor_demo::units::rad_per_s;
use motor_demo_api::{ControlMode, Profile, SensorMode};
use tokio::task::LocalSet;
use tokio::time::{Instant, sleep};
use wire_weaver::prelude::CommonErrorOwned;
use wire_weaver_client::Hold;
use ww_client_server::hold::HoldEnd;
use ww_si::{Ampere, AngularVelocity, Prefix, Ratio};

const ERPM: f32 = 6_000.0;
/// Time the motor gets to reach the speed asked for.
const SPIN_UP: Duration = Duration::from_secs(1);
const MS: Duration = Duration::from_millis(1);

/// Runs `test` beside a device that starts at rest, on the path it is given.
async fn with_device<F: Future<Output = ()>>(path: &str, test: impl FnOnce(String) -> F) {
    let local = LocalSet::new();
    let bound = device::bind(&Medium::SimulatedUdp(path.into())).unwrap();
    let opts = Options {
        profile: Profile::Off,
        ..Options::default()
    };
    local.spawn_local(bound.serve(opts));
    local.run_until(test(path.to_string())).await;
}

async fn connect(path: &str) -> MotorDemo {
    MotorDemo::config(|c| c.in_process_path(path.to_string()))
        .connect()
        .await
        .unwrap()
}

/// The speed target of [ERPM], rad/s.
fn full() -> f32 {
    rad_per_s(ERPM)
}

async fn mode(client: &MotorDemo) -> ControlMode {
    client.control().read_mode().read().await.unwrap()
}

/// The speed target, rad/s.
async fn target(client: &MotorDemo) -> f32 {
    let target = client.control().read_speed_target().read().await.unwrap();
    target.to_f32()
}

/// The measured electrical speed, rad/s.
async fn speed(client: &MotorDemo) -> f32 {
    let speed = client.control().read_speed_electrical().read().await;
    speed.unwrap().to_f32()
}

/// Takes the hold and runs the motor at [ERPM].
async fn drive(client: &MotorDemo) -> Hold {
    let control = client.control();
    let hold = control.hold("holder").auto_feed().take().await.unwrap();
    let asked = AngularVelocity::new(Prefix::Unit, full());
    control.write_speed_target(asked).write().await.unwrap();
    control
        .write_mode(ControlMode::Speed)
        .write()
        .await
        .unwrap();
    sleep(SPIN_UP).await;
    let now = speed(client).await;
    assert!((now - full()).abs() < 0.1 * full(), "{now} rad/s");
    hold
}

/// What the motor did at one time after a hold.
#[derive(Debug)]
struct Seen {
    at: Duration,
    target: f32,
    speed: f32,
}

/// Looks every 20 ms until the drive is off.
async fn watch_until_off(client: &MotorDemo) -> Vec<Seen> {
    let from = Instant::now();
    let mut seen = vec![];
    loop {
        let at = from.elapsed();
        let off = mode(client).await == ControlMode::Off;
        seen.push(Seen {
            at,
            target: target(client).await,
            speed: speed(client).await,
        });
        if off {
            return seen;
        }
        assert!(at < Duration::from_secs(4), "still on: {seen:?}");
        sleep(20 * MS).await;
    }
}

/// The speed target goes down in ten steps over 1 s, the motor follows, and the drive is off at zero. Returns when the
/// first step was seen.
fn assert_ramp(seen: &[Seen]) -> Duration {
    for pair in seen.windows(2) {
        assert!(pair[1].target <= pair[0].target + 0.5, "{seen:?}");
    }
    let mut steps: Vec<i32> = seen
        .iter()
        .map(|s| (s.target / full() * 10.0).round() as i32)
        .collect();
    steps.dedup();
    // the first step may be done before the first look
    if steps.first() == Some(&9) {
        steps.insert(0, 10);
    }
    // each tenth on the way, so that a jump fails
    assert_eq!(steps, [10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0], "{seen:?}");
    let first = seen.iter().find(|s| s.target < 0.95 * full()).unwrap().at;
    let last = seen.last().unwrap();
    let took = last.at - first;
    assert!(
        took > 900 * MS && took < 1_100 * MS,
        "{took:?} from the first step to off"
    );
    assert!(last.target.abs() < 0.5, "{last:?}");
    assert!(last.speed.abs() < 0.15 * full(), "{last:?}");
    assert!(
        seen.iter()
            .any(|s| s.speed > 0.2 * full() && s.speed < 0.8 * full()),
        "the motor did not follow the ramp: {seen:?}"
    );
    first
}

/// The holder's link goes away and nothing tells the device that the hold is over: it lapses after the hold time (1 s,
/// counted from the last sign of life, which is up to 250 ms before), then the ramp runs.
#[tokio::test(start_paused = true)]
async fn holder_that_vanishes_is_ramped_down() {
    with_device("motor_demo/vanish", |path| async move {
        let holder = connect(&path).await;
        let viewer = connect(&path).await;
        let hold = drive(&holder).await;
        holder.cmd.disconnect().keep_streams().await.unwrap();
        // no `End` from a drop
        std::mem::forget(hold);
        let first = assert_ramp(&watch_until_off(&viewer).await);
        assert!(first > 700 * MS && first < 1_100 * MS, "{first:?}");
        sleep(500 * MS).await;
        assert_eq!(mode(&viewer).await, ControlMode::Off);
        assert!(speed(&viewer).await.abs() < 0.15 * full());
    })
    .await;
}

#[tokio::test(start_paused = true)]
async fn normal_end_ramps_down_at_once() {
    with_device("motor_demo/end", |path| async move {
        let holder = connect(&path).await;
        let hold = drive(&holder).await;
        hold.end(HoldEnd::Closed).send().await.unwrap();
        let first = assert_ramp(&watch_until_off(&holder).await);
        assert!(first < 100 * MS, "{first:?}");
    })
    .await;
}

/// A viewer that says goodbye and one whose link just goes, both while the holder lives.
#[tokio::test(start_paused = true)]
async fn viewers_that_leave_change_nothing() {
    with_device("motor_demo/viewers", |path| async move {
        let holder = connect(&path).await;
        let hold = drive(&holder).await;
        let polite = connect(&path).await;
        let gone = connect(&path).await;
        assert_eq!(mode(&polite).await, ControlMode::Speed);
        assert_eq!(mode(&gone).await, ControlMode::Speed);
        polite.cmd.disconnect().asynch().await.unwrap();
        gone.cmd.disconnect().keep_streams().await.unwrap();
        // several hold times
        sleep(Duration::from_secs(3)).await;
        hold.check().unwrap();
        assert_eq!(mode(&holder).await, ControlMode::Speed);
        assert!((target(&holder).await - full()).abs() < 0.5);
        assert!((speed(&holder).await - full()).abs() < 0.1 * full());
    })
    .await;
}

#[tokio::test(start_paused = true)]
async fn driving_without_a_hold_is_refused() {
    with_device("motor_demo/refused", |path| async move {
        let client = connect(&path).await;
        let control = client.control();
        let sim = client.sim();
        let asked = AngularVelocity::new(Prefix::Unit, full());
        for refused in [
            control.write_mode(ControlMode::Speed).write().await,
            control.write_speed_target(asked).write().await,
            control
                .write_current_target(Ampere::from_f32(2.0))
                .write()
                .await,
            control
                .write_duty_target(Ratio::from_f32(0.2))
                .write()
                .await,
            sim.write_profile(Profile::SpeedSteps).write().await,
        ] {
            let err = refused.expect_err("driving without a hold");
            assert!(
                matches!(err.common(), Some(CommonErrorOwned::WrongState { .. })),
                "{err:?}"
            );
        }
        // what doesn't make the motor turn needs none
        control
            .write_sensor_mode(SensorMode::Hybrid)
            .write()
            .await
            .unwrap();
        sim.write_profile(Profile::Off).write().await.unwrap();
        sleep(SPIN_UP).await;
        assert_eq!(mode(&client).await, ControlMode::Off);
        assert_eq!(target(&client).await, 0.0);
        assert!(speed(&client).await.abs() < 1.0);
    })
    .await;
}

#[tokio::test(start_paused = true)]
async fn nobody_takes_over_a_ramp() {
    with_device("motor_demo/takeover", |path| async move {
        let holder = connect(&path).await;
        let hold = drive(&holder).await;
        hold.end(HoldEnd::Closed).send().await.unwrap();
        sleep(300 * MS).await;
        let late = connect(&path).await;
        let control = late.control();
        control
            .hold("late")
            .take()
            .await
            .expect_err("a hold during the ramp");
        control
            .write_mode(ControlMode::Speed)
            .write()
            .await
            .expect_err("a write during the ramp");
        watch_until_off(&late).await;
        sleep(100 * MS).await;
        let _hold = control.hold("late").auto_feed().take().await.unwrap();
        assert_eq!(mode(&late).await, ControlMode::Off);
        assert_eq!(target(&late).await, 0.0);
    })
    .await;
}

/// The built-in speed steps a holder started end with the hold.
#[tokio::test(start_paused = true)]
async fn speed_steps_of_a_holder_end_with_its_hold() {
    with_device("motor_demo/steps", |path| async move {
        let client = connect(&path).await;
        let hold = client.control().hold("holder").auto_feed().take().await;
        let hold = hold.unwrap();
        let sim = client.sim();
        sim.write_profile(Profile::SpeedSteps)
            .write()
            .await
            .unwrap();
        sleep(SPIN_UP).await;
        assert_eq!(mode(&client).await, ControlMode::Speed);
        hold.end(HoldEnd::Closed).send().await.unwrap();
        sleep(Duration::from_secs(2)).await;
        assert_eq!(mode(&client).await, ControlMode::Off);
        assert_eq!(sim.read_profile().read().await.unwrap(), Profile::Off);
        assert_eq!(target(&client).await, 0.0);
    })
    .await;
}

/// Runs `motor_demo observe` against the device at `addr`, returns what it printed.
async fn observe_cli(addr: &str, args: &[&str]) -> String {
    let mut command = std::process::Command::new(env!("CARGO_BIN_EXE_motor_demo"));
    command.args(["observe", "--udp", addr, "--duration", "500ms"]);
    command.args(args);
    let out = tokio::task::spawn_blocking(move || command.output())
        .await
        .unwrap()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    String::from_utf8_lossy(&out.stdout).into_owned()
}

/// The CLI takes the hold to drive and ends it on exit; only looking, it takes none.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn cli_holds_only_to_drive() {
    let dev = device::spawn(
        Medium::Udp("127.0.0.1:0".parse().unwrap()),
        Options {
            profile: Profile::Off,
            ..Options::default()
        },
    )
    .unwrap();
    let addr = dev.udp_addr.unwrap().to_string();
    let out = observe_cli(&addr, &["--mode", "speed", "--erpm", "3000"]).await;
    assert!(out.contains("hold ended"), "{out}");
    let client = MotorDemo::config(|c| c.udp_addr(addr.clone()))
        .connect()
        .await
        .unwrap();
    let deadline = Instant::now() + Duration::from_secs(10);
    while mode(&client).await != ControlMode::Off {
        assert!(Instant::now() < deadline, "the drive stays on");
        sleep(20 * MS).await;
    }
    // while this hold lives, a CLI that took one would be refused
    let _hold = client.control().hold("test").auto_feed().take().await;
    let _hold = _hold.unwrap();
    let out = observe_cli(&addr, &[]).await;
    assert!(!out.contains("hold ended"), "{out}");
}
