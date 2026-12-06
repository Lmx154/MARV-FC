use core::f32::consts::PI;

use crate::rotation::Rotation;

pub const GRAVITY_MPS2: f32 = 9.806_65;

pub const GYRO_SAMPLES: u32 = 125;

pub const GYRO_MOVING_SD_RADS: f32 = 48.0 * (2000.0 / 32768.0) * PI / 180.0;

pub const GYRO_FULL_SCALE_RADS: f32 = 2000.0 * PI / 180.0;

pub const ACCEL_WINDOW: u32 = 50;

pub const ACCEL_CONVERGENCE_MPS2: f32 = 0.05;

pub const ACCEL_WINDOWS: u32 = 20;

pub const ACCEL_OFFSET_MAX_MPS2: f32 = GRAVITY_MPS2;

pub const IMUS: usize = 2;

pub const MAG_DURATION_US: u64 = 30_000_000;

pub const MAG_RADIUS_MIN_UT: f32 = 15.0;

pub const MAG_RADIUS_MAX_UT: f32 = 95.0;

pub const MAG_OFFSET_MAX_UT: f32 = 200.0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stats3 {
    n: u32,
    mean: [f32; 3],
    m2: [f32; 3],
}

impl Stats3 {
    pub const fn new() -> Self {
        Self {
            n: 0,
            mean: [0.0; 3],
            m2: [0.0; 3],
        }
    }

    pub fn push(&mut self, x_any: [f32; 3]) {
        self.n = self.n.saturating_add(1);
        let n = self.n as f32;
        for ((mean, m2), x) in self.mean.iter_mut().zip(self.m2.iter_mut()).zip(x_any) {
            let old = *mean;
            *mean = old + (x - old) / n;
            *m2 += (x - old) * (x - *mean);
        }
    }

    pub const fn count(&self) -> u32 {
        self.n
    }

    pub const fn mean_any(&self) -> [f32; 3] {
        self.mean
    }

    pub fn variance_any(&self) -> [f32; 3] {
        if self.n < 2 {
            return [0.0; 3];
        }
        let d = (self.n - 1) as f32;
        self.m2.map(|m2| m2 / d)
    }
}

pub fn sqrt_any(s_any: f32) -> f32 {
    if s_any.is_nan() || s_any <= 0.0 {
        return 0.0;
    }
    let mut x = s_any.max(1.0);
    for _ in 0..40 {
        x = 0.5 * (x + s_any / x);
    }
    x
}

pub fn norm3_any(v_any: [f32; 3]) -> f32 {
    sqrt_any(v_any.iter().map(|x| x * x).sum::<f32>())
}

fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ax - bx, ay - by, az - bz]
}

fn add(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    let [ax, ay, az] = a;
    let [bx, by, bz] = b;
    [ax + bx, ay + by, az + bz]
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuOffsets {
    pub gyro_rads: [f32; 3],
    pub accel_mps2: [f32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GyroAccel {
    pub gyro_rads: [f32; 3],
    pub accel_mps2: [f32; 3],
}

impl ImuOffsets {
    pub const ZERO: Self = Self {
        gyro_rads: [0.0; 3],
        accel_mps2: [0.0; 3],
    };

    pub fn remove(&self, gyro_rads: [f32; 3], accel_mps2: [f32; 3]) -> GyroAccel {
        GyroAccel {
            gyro_rads: sub(gyro_rads, self.gyro_rads),
            accel_mps2: sub(accel_mps2, self.accel_mps2),
        }
    }

    #[inline(always)]
    pub fn publish(
        &self,
        mount: Rotation,
        board: Rotation,
        gyro_rads: [f32; 3],
        accel_mps2: [f32; 3],
    ) -> GyroAccel {
        let GyroAccel {
            gyro_rads: gyro,
            accel_mps2: accel,
        } = self.remove(mount.rotate_any(gyro_rads), mount.rotate_any(accel_mps2));
        GyroAccel {
            gyro_rads: board.rotate_any(gyro),
            accel_mps2: board.rotate_any(accel),
        }
    }

    pub fn unpublish(
        &self,
        board: Rotation,
        gyro_rads: [f32; 3],
        accel_mps2: [f32; 3],
    ) -> GyroAccel {
        self.restore(
            board.rotate_inverse_any(gyro_rads),
            board.rotate_inverse_any(accel_mps2),
        )
    }

    pub fn restore(&self, gyro_rads: [f32; 3], accel_mps2: [f32; 3]) -> GyroAccel {
        GyroAccel {
            gyro_rads: add(gyro_rads, self.gyro_rads),
            accel_mps2: add(accel_mps2, self.accel_mps2),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    NoImu,
    Moving,
    OffsetTooLarge,
    NotRotated,
    OffsetOutOfRange,
    Cancelled,
}

impl Failure {
    pub const fn text(self) -> &'static str {
        match self {
            Self::NoImu => "no IMU Ok",
            Self::Moving => "moving",
            Self::OffsetTooLarge => "offset too large",
            Self::NotRotated => "not rotated",
            Self::OffsetOutOfRange => "offset out of range",
            Self::Cancelled => "cancelled",
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Fresh(Option<u32>);

impl Fresh {
    fn take(&mut self, seq: u32) -> bool {
        let fresh = self.0 != Some(seq);
        self.0 = Some(seq);
        fresh
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GyroCal {
    fresh: Fresh,
    stats: Stats3,
}

impl GyroCal {
    pub const fn new() -> Self {
        Self {
            fresh: Fresh(None),
            stats: Stats3::new(),
        }
    }

    pub fn push(&mut self, seq: u32, gyro_rads: [f32; 3]) {
        if self.fresh.take(seq) && self.stats.count() < GYRO_SAMPLES {
            self.stats.push(gyro_rads);
        }
    }

    pub const fn count(&self) -> u32 {
        self.stats.count()
    }

    pub fn percent(&self) -> u8 {
        (self.stats.count().min(GYRO_SAMPLES) * 100 / GYRO_SAMPLES) as u8
    }

    pub fn result_rads(&self) -> Option<Result<[f32; 3], Failure>> {
        if self.stats.count() < GYRO_SAMPLES {
            return None;
        }
        let limit = GYRO_MOVING_SD_RADS * GYRO_MOVING_SD_RADS;
        Some(if self.stats.variance_any().iter().any(|v| *v > limit) {
            Err(Failure::Moving)
        } else {
            Ok(self.stats.mean_any())
        })
    }
}

pub const BODY_GRAVITY_MPS2: [f32; 3] = [0.0, 0.0, -GRAVITY_MPS2];

pub fn board_gravity_mps2(board: Rotation) -> [f32; 3] {
    board.rotate_inverse_any(BODY_GRAVITY_MPS2)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AccelCal {
    expected: [f32; 3],
    fresh: Fresh,
    sum: [f32; 3],
    in_window: u32,
    windows: u32,
    last: Option<[f32; 3]>,
    done: Option<Result<[f32; 3], Failure>>,
}

impl AccelCal {
    pub const fn new(expected_mps2: [f32; 3]) -> Self {
        Self {
            expected: expected_mps2,
            fresh: Fresh(None),
            sum: [0.0; 3],
            in_window: 0,
            windows: 0,
            last: None,
            done: None,
        }
    }

    pub fn push(&mut self, seq: u32, accel_mps2: [f32; 3]) {
        if !self.fresh.take(seq) || self.done.is_some() {
            return;
        }
        self.sum = add(self.sum, accel_mps2);
        self.in_window += 1;
        if self.in_window < ACCEL_WINDOW {
            return;
        }
        let average = self.sum.map(|s| s / ACCEL_WINDOW as f32);
        self.sum = [0.0; 3];
        self.in_window = 0;
        self.windows += 1;
        let diff = self.last.map(|last| sub(last, average));
        if let (Some(last), Some(d)) = (self.last, diff)
            && d.iter().map(|x| x * x).sum::<f32>() < ACCEL_CONVERGENCE_MPS2 * ACCEL_CONVERGENCE_MPS2
        {
            let mean = add(last, average).map(|x| 0.5 * x);
            let offset = sub(mean, self.expected);
            self.done = Some(if offset.iter().all(|o| o.abs() <= ACCEL_OFFSET_MAX_MPS2) {
                Ok(offset)
            } else {
                Err(Failure::OffsetTooLarge)
            });
        } else if self.windows >= ACCEL_WINDOWS {
            self.done = Some(Err(Failure::Moving));
        } else {
            self.last = Some(average);
        }
    }

    pub const fn windows(&self) -> u32 {
        self.windows
    }

    pub fn percent(&self) -> u8 {
        if self.done.is_some() {
            100
        } else {
            (self.windows.min(ACCEL_WINDOWS) * 100 / ACCEL_WINDOWS) as u8
        }
    }

    pub const fn result_mps2(&self) -> Option<Result<[f32; 3], Failure>> {
        self.done
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagFit {
    pub offset_ut: [f32; 3],
    pub radius_ut: [f32; 3],
}

pub fn mag_raw_ut(published_ut: [f32; 3], offsets_ut: [f32; 3]) -> [f32; 3] {
    add(published_ut, offsets_ut)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MagOutcome {
    Running,
    Done(MagFit),
    Failed(Failure, Option<MagFit>),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagCal {
    fresh: Fresh,
    start_us: Option<u64>,
    elapsed_us: u64,
    min: [f32; 3],
    max: [f32; 3],
    cancelled: bool,
}

impl Default for MagCal {
    fn default() -> Self {
        Self::new()
    }
}

impl MagCal {
    pub const fn new() -> Self {
        Self {
            fresh: Fresh(None),
            start_us: None,
            elapsed_us: 0,
            min: [f32::INFINITY; 3],
            max: [f32::NEG_INFINITY; 3],
            cancelled: false,
        }
    }

    pub fn push(&mut self, seq: u32, t_us: u64, field_ut: [f32; 3]) {
        if self.cancelled || self.done() || !self.fresh.take(seq) {
            return;
        }
        let start = *self.start_us.get_or_insert(t_us);
        self.elapsed_us = t_us.saturating_sub(start);
        if self.done() {
            return;
        }
        for ((min, max), x) in self.min.iter_mut().zip(self.max.iter_mut()).zip(field_ut) {
            if x < *min {
                *min = x;
            }
            if x > *max {
                *max = x;
            }
        }
    }

    fn done(&self) -> bool {
        self.elapsed_us >= MAG_DURATION_US
    }

    pub fn percent(&self) -> u8 {
        (self.elapsed_us.min(MAG_DURATION_US) * 100 / MAG_DURATION_US) as u8
    }

    pub fn cancel(&mut self) {
        self.cancelled = true;
    }

    pub fn outcome(&self) -> MagOutcome {
        if self.cancelled {
            return MagOutcome::Failed(Failure::Cancelled, None);
        }
        if !self.done() {
            return MagOutcome::Running;
        }
        let mut fit = MagFit {
            offset_ut: [0.0; 3],
            radius_ut: [0.0; 3],
        };
        for (i, (min, max)) in self.min.iter().zip(self.max.iter()).enumerate() {
            if let (Some(o), Some(r)) = (fit.offset_ut.get_mut(i), fit.radius_ut.get_mut(i)) {
                *o = 0.5 * (max + min);
                *r = 0.5 * (max - min);
            }
        }
        if !fit
            .radius_ut
            .iter()
            .all(|r| *r > MAG_RADIUS_MIN_UT && *r < MAG_RADIUS_MAX_UT)
        {
            return MagOutcome::Failed(Failure::NotRotated, Some(fit));
        }
        if !fit.offset_ut.iter().all(|o| o.abs() <= MAG_OFFSET_MAX_UT) {
            return MagOutcome::Failed(Failure::OffsetOutOfRange, Some(fit));
        }
        MagOutcome::Done(fit)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Gyro,
    Accel,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Imu {
    Gyro(GyroCal),
    Accel(AccelCal),
}

impl Imu {
    fn result(&self) -> Option<Result<[f32; 3], Failure>> {
        match self {
            Self::Gyro(g) => g.result_rads(),
            Self::Accel(a) => a.result_mps2(),
        }
    }

    fn percent(&self) -> u8 {
        match self {
            Self::Gyro(g) => g.percent(),
            Self::Accel(a) => a.percent(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outcome {
    Running,
    Done {
        offsets_any: [Option<[f32; 3]>; IMUS],
    },
    Failed(Failure, Option<usize>),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    kind: Kind,
    imus: [Option<Imu>; IMUS],
    cancelled: bool,
}

impl Run {
    pub fn start(kind: Kind, ok: [bool; IMUS], board: Rotation) -> Result<Self, Failure> {
        if !ok.iter().any(|o| *o) {
            return Err(Failure::NoImu);
        }
        let imus = ok.map(|o| {
            o.then_some(match kind {
                Kind::Gyro => Imu::Gyro(GyroCal::new()),
                Kind::Accel => Imu::Accel(AccelCal::new(board_gravity_mps2(board))),
            })
        });
        Ok(Self {
            kind,
            imus,
            cancelled: false,
        })
    }

    pub const fn kind(&self) -> Kind {
        self.kind
    }

    pub fn includes(&self, imu: usize) -> bool {
        matches!(self.imus.get(imu), Some(Some(_)))
    }

    pub fn push(&mut self, imu: usize, seq: u32, gyro_rads: [f32; 3], accel_mps2: [f32; 3]) {
        if self.cancelled {
            return;
        }
        match self.imus.get_mut(imu) {
            Some(Some(Imu::Gyro(g))) => g.push(seq, gyro_rads),
            Some(Some(Imu::Accel(a))) => a.push(seq, accel_mps2),
            _ => {}
        }
    }

    pub fn percent(&self) -> u8 {
        self.imus
            .iter()
            .flatten()
            .map(Imu::percent)
            .min()
            .unwrap_or(100)
    }

    pub fn cancel(&mut self) {
        self.cancelled = true;
    }

    pub fn outcome(&self) -> Outcome {
        if self.cancelled {
            return Outcome::Failed(Failure::Cancelled, None);
        }
        let mut offsets = [None; IMUS];
        let mut running = false;
        for (i, (slot, out)) in self.imus.iter().zip(offsets.iter_mut()).enumerate() {
            match slot.as_ref().map(Imu::result) {
                None => {}
                Some(None) => running = true,
                Some(Some(Err(why))) => return Outcome::Failed(why, Some(i)),
                Some(Some(Ok(offset))) => *out = Some(offset),
            }
        }
        if running {
            Outcome::Running
        } else {
            Outcome::Done { offsets_any: offsets }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BIAS: [f32; 3] = [0.012, -0.034, 0.005];

    fn close(a: [f32; 3], b: [f32; 3], tol: f32) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() <= tol)
    }

    fn feed(run: &mut Run, sample: impl Fn(u32) -> ([f32; 3], [f32; 3])) -> Outcome {
        for seq in 0..10_000u32 {
            let (g, a) = sample(seq);
            run.push(0, seq, g, a);
            run.push(1, seq, g, a);
            if run.outcome() != Outcome::Running {
                return run.outcome();
            }
        }
        run.outcome()
    }

    #[test]
    fn constants_are_the_sources_numbers() {
        assert!((GYRO_MOVING_SD_RADS * 180.0 / PI - 2.929_687_5).abs() < 1e-5);
        assert!((GYRO_FULL_SCALE_RADS - 34.906_585).abs() < 1e-4);
        assert_eq!(MAG_DURATION_US, 30_000_000);
        assert_eq!(MAG_RADIUS_MIN_UT, 15.0);
        assert_eq!(MAG_RADIUS_MAX_UT, 95.0);
        assert_eq!(GYRO_SAMPLES, 125);
        assert_eq!(ACCEL_WINDOW * ACCEL_WINDOWS, 1000);
        assert_eq!(ACCEL_OFFSET_MAX_MPS2, 9.806_65);
    }

    #[test]
    fn a_still_gyro_record_gives_its_mean_as_the_offset() {
        let mut run = Run::start(Kind::Gyro, [true, true], Rotation::None).unwrap();
        let out = feed(&mut run, |seq| {
            let n = if seq % 2 == 0 { 0.001 } else { -0.001 };
            (BIAS.map(|b| b + n), BODY_GRAVITY_MPS2)
        });
        let Outcome::Done { offsets_any: [Some(a), Some(b)] } = out else {
            panic!("{out:?}");
        };
        assert!(close(a, BIAS, 2e-5), "{a:?}");
        assert_eq!(a, b);
        assert_eq!(run.percent(), 100);
    }

    #[test]
    fn the_gyro_moving_limit_is_betaflights_standard_deviation() {
        let n = GYRO_SAMPLES as f32;
        let factor = ((n + 1.0) / n).sqrt();
        let at = GYRO_MOVING_SD_RADS / factor;
        for (scale, expect_moving) in [(0.99, false), (1.01, true)] {
            let d = at * scale;
            let mut run = Run::start(Kind::Gyro, [true, false], Rotation::None).unwrap();
            let out = feed(&mut run, |seq| {
                let x = if seq % 2 == 0 { d } else { -d };
                ([x, 0.0, 0.0], [0.0; 3])
            });
            if expect_moving {
                assert_eq!(out, Outcome::Failed(Failure::Moving, Some(0)), "{scale}");
            } else {
                assert!(
                    matches!(out, Outcome::Done { offsets_any: [Some(_), None] }),
                    "{scale} {out:?}"
                );
            }
        }
    }

    #[test]
    fn a_large_still_gyro_mean_is_the_offset_there_is_no_limit_but_the_stores() {
        let mut run = Run::start(Kind::Gyro, [true, true], Rotation::None).unwrap();
        let out = feed(&mut run, |_| ([0.0, 20.0, -20.0], [0.0; 3]));
        let Outcome::Done { offsets_any: [Some(a), Some(_)] } = out else {
            panic!("{out:?}");
        };
        assert!(close(a, [0.0, 20.0, -20.0], 1e-4));
    }

    #[test]
    fn a_repeated_seq_is_counted_once() {
        let mut g = GyroCal::new();
        for _ in 0..10 {
            g.push(7, BIAS);
        }
        assert_eq!(g.count(), 1);
        g.push(8, BIAS);
        g.push(8, BIAS);
        assert_eq!(g.count(), 2);
        let mut a = AccelCal::new(BODY_GRAVITY_MPS2);
        for _ in 0..(ACCEL_WINDOW * 3) {
            a.push(3, [0.0, 0.0, -GRAVITY_MPS2]);
        }
        assert_eq!(a.windows(), 0);
        let mut run = Run::start(Kind::Gyro, [true, true], Rotation::None).unwrap();
        for seq in 0..(GYRO_SAMPLES - 1) {
            run.push(0, seq, BIAS, [0.0; 3]);
            run.push(0, seq, BIAS, [0.0; 3]);
            run.push(1, seq, BIAS, [0.0; 3]);
        }
        assert_eq!(run.outcome(), Outcome::Running);
        assert_eq!(run.percent(), 99);
    }

    #[test]
    fn the_level_accel_offset_is_the_mean_minus_body_gravity_on_z() {
        let mean = [0.15, -0.21, -GRAVITY_MPS2 + 0.08];
        let mut run = Run::start(Kind::Accel, [true, true], Rotation::None).unwrap();
        let out = feed(&mut run, |seq| {
            let n = if seq % 2 == 0 { 0.01 } else { -0.01 };
            ([0.0; 3], mean.map(|m| m + n))
        });
        let Outcome::Done { offsets_any: [Some(a), Some(b)] } = out else {
            panic!("{out:?}");
        };
        assert!(close(a, [0.15, -0.21, 0.08], 1e-4), "{a:?}");
        assert_eq!(a, b);
        let mut cal = AccelCal::new(BODY_GRAVITY_MPS2);
        for seq in 0..(2 * ACCEL_WINDOW) {
            cal.push(seq, mean);
        }
        assert!(matches!(cal.result_mps2(), Some(Ok(_))));
        assert_eq!(cal.windows(), 2);
    }

    #[test]
    fn the_accel_convergence_limit_is_ardupilots() {
        for (step, converges) in [(0.049f32, true), (0.051, false)] {
            let mut cal = AccelCal::new(BODY_GRAVITY_MPS2);
            for seq in 0..(ACCEL_WINDOW * ACCEL_WINDOWS + 10) {
                let w = (seq / ACCEL_WINDOW) as f32;
                cal.push(seq, [w * step, 0.0, -GRAVITY_MPS2]);
            }
            if converges {
                assert!(matches!(cal.result_mps2(), Some(Ok(_))), "{step}");
                assert_eq!(cal.windows(), 2);
            } else {
                assert_eq!(cal.result_mps2(), Some(Err(Failure::Moving)), "{step}");
                assert_eq!(cal.windows(), ACCEL_WINDOWS);
            }
        }
    }

    #[test]
    fn an_accel_offset_beyond_gravity_fails() {
        for (z, ok) in [(-0.01f32, true), (0.01, false)] {
            let mut run = Run::start(Kind::Accel, [true, false], Rotation::None).unwrap();
            let out = feed(&mut run, |_| ([0.0; 3], [0.0, 0.0, z]));
            if ok {
                assert!(matches!(out, Outcome::Done { offsets_any: [Some(_), None] }), "{z} {out:?}");
            } else {
                assert_eq!(
                    out,
                    Outcome::Failed(Failure::OffsetTooLarge, Some(0)),
                    "{z}"
                );
            }
        }
    }

    #[test]
    fn a_cancelled_run_gives_no_offset() {
        let mut run = Run::start(Kind::Gyro, [true, true], Rotation::None).unwrap();
        for seq in 0..60 {
            run.push(0, seq, BIAS, [0.0; 3]);
            run.push(1, seq, BIAS, [0.0; 3]);
        }
        run.cancel();
        for seq in 60..400 {
            run.push(0, seq, BIAS, [0.0; 3]);
            run.push(1, seq, BIAS, [0.0; 3]);
        }
        assert_eq!(run.outcome(), Outcome::Failed(Failure::Cancelled, None));
    }

    #[test]
    fn a_missing_imu_is_skipped_and_none_fails() {
        assert_eq!(
            Run::start(Kind::Gyro, [false, false], Rotation::None),
            Err(Failure::NoImu)
        );
        assert_eq!(
            Run::start(Kind::Accel, [false, false], Rotation::None),
            Err(Failure::NoImu)
        );
        let mut run = Run::start(Kind::Gyro, [false, true], Rotation::None).unwrap();
        assert!(!run.includes(0) && run.includes(1));
        let out = feed(&mut run, |_| (BIAS, [0.0; 3]));
        let Outcome::Done { offsets_any: [None, Some(b)] } = out else {
            panic!("{out:?}");
        };
        assert!(close(b, BIAS, 1e-6));
        let mut run = Run::start(Kind::Gyro, [true, true], Rotation::None).unwrap();
        for seq in 0..GYRO_SAMPLES {
            let x = if seq % 2 == 0 { 0.2 } else { -0.2 };
            run.push(0, seq, BIAS, [0.0; 3]);
            run.push(1, seq, [x, 0.0, 0.0], [0.0; 3]);
        }
        assert_eq!(run.outcome(), Outcome::Failed(Failure::Moving, Some(1)));
    }

    const MOUNT: Rotation = Rotation::Roll180;
    const GYRO_OFF: [f32; 3] = [0.012, -0.034, 0.005];
    const ACCEL_OFF: [f32; 3] = [0.15, -0.21, 0.08];

    fn chip_sample(board: Rotation) -> ([f32; 3], [f32; 3]) {
        let accel_board = board_gravity_mps2(board);
        let accel_board = [
            accel_board[0] + ACCEL_OFF[0],
            accel_board[1] + ACCEL_OFF[1],
            accel_board[2] + ACCEL_OFF[2],
        ];
        (
            MOUNT.rotate_inverse_any(GYRO_OFF),
            MOUNT.rotate_inverse_any(accel_board),
        )
    }

    #[test]
    fn publish_and_unpublish_give_the_mounted_chip_sample_with_a_non_involutive_board() {
        let board = Rotation::Yaw90;
        let off = ImuOffsets {
            gyro_rads: GYRO_OFF,
            accel_mps2: ACCEL_OFF,
        };
        let (gyro, accel) = ([0.3, -0.7, 1.1], [1.0, -2.0, 3.0]);
        let GyroAccel {
            gyro_rads: pg,
            accel_mps2: pa,
        } = off.publish(MOUNT, board, gyro, accel);
        assert!(close(
            pg,
            board.rotate_any(sub(MOUNT.rotate_any(gyro), GYRO_OFF)),
            1e-6
        ));
        assert!(close(
            pa,
            board.rotate_any(sub(MOUNT.rotate_any(accel), ACCEL_OFF)),
            1e-6
        ));
        let GyroAccel {
            gyro_rads: g2,
            accel_mps2: a2,
        } = off.unpublish(board, pg, pa);
        assert!(close(g2, MOUNT.rotate_any(gyro), 1e-5), "{g2:?}");
        assert!(close(a2, MOUNT.rotate_any(accel), 1e-5), "{a2:?}");
    }

    #[test]
    fn the_calibrations_recover_the_injected_offsets_through_a_yaw_90_board() {
        let board = Rotation::Yaw90;
        let (chip_gyro, chip_accel) = chip_sample(board);
        let GyroAccel {
            gyro_rads: pg,
            accel_mps2: pa,
        } = ImuOffsets::ZERO.publish(MOUNT, board, chip_gyro, chip_accel);
        let GyroAccel {
            gyro_rads: g,
            accel_mps2: a,
        } = ImuOffsets::ZERO.unpublish(board, pg, pa);
        let mut run = Run::start(Kind::Gyro, [true, true], board).unwrap();
        let out = feed(&mut run, |_| (g, a));
        let Outcome::Done { offsets_any: [Some(og), Some(_)] } = out else {
            panic!("{out:?}");
        };
        assert!(close(og, GYRO_OFF, 1e-5), "{og:?}");
        let mut run = Run::start(Kind::Accel, [true, true], board).unwrap();
        let out = feed(&mut run, |_| (g, a));
        let Outcome::Done { offsets_any: [Some(oa), Some(ob)] } = out else {
            panic!("{out:?}");
        };
        assert!(close(oa, ACCEL_OFF, 1e-4), "{oa:?}");
        assert_eq!(oa, ob);
    }

    #[test]
    fn the_accel_reference_is_the_body_gravity_in_the_board_frame() {
        assert_eq!(board_gravity_mps2(Rotation::None), [0.0, 0.0, -GRAVITY_MPS2]);
        assert_eq!(board_gravity_mps2(Rotation::Roll180), [0.0, 0.0, GRAVITY_MPS2]);
        assert!(close(
            board_gravity_mps2(Rotation::Yaw90),
            [0.0, 0.0, -GRAVITY_MPS2],
            1e-6
        ));
        assert_eq!(
            Rotation::Yaw90.rotate_inverse_any([1.0, 0.0, 0.0]),
            [0.0, -1.0, 0.0]
        );
    }

    #[test]
    fn offsets_are_removed_and_restored() {
        let off = ImuOffsets {
            gyro_rads: BIAS,
            accel_mps2: [0.1, -0.2, 0.3],
        };
        let GyroAccel {
            gyro_rads: g,
            accel_mps2: a,
        } = off.remove([0.1, 0.2, 0.3], [1.0, 2.0, 3.0]);
        assert!(close(g, [0.088, 0.234, 0.295], 1e-6));
        assert!(close(a, [0.9, 2.2, 2.7], 1e-6));
        let GyroAccel {
            gyro_rads: g2,
            accel_mps2: a2,
        } = off.restore(g, a);
        assert!(close(g2, [0.1, 0.2, 0.3], 1e-6) && close(a2, [1.0, 2.0, 3.0], 1e-6));
        assert_eq!(
            ImuOffsets::ZERO.remove(BIAS, BIAS),
            GyroAccel {
                gyro_rads: BIAS,
                accel_mps2: BIAS
            }
        );
    }

    #[test]
    fn stats_and_norm() {
        let mut s = Stats3::new();
        assert_eq!(s.variance_any(), [0.0; 3]);
        for x in [1.0f32, 2.0, 3.0, 4.0] {
            s.push([x, -x, 0.0]);
        }
        assert!(close(s.mean_any(), [2.5, -2.5, 0.0], 1e-6));
        assert!(close(s.variance_any(), [5.0 / 3.0, 5.0 / 3.0, 0.0], 1e-6));
        assert!((norm3_any([3.0, 4.0, 0.0]) - 5.0).abs() < 1e-6);
        assert!((norm3_any([0.003, 0.004, 0.0]) - 0.005).abs() < 1e-8);
        assert_eq!(norm3_any([0.0; 3]), 0.0);
        assert!((sqrt_any(2.5e-5) - 0.005).abs() < 1e-8);
        assert_eq!(sqrt_any(-1.0), 0.0);
    }

    const CENTRE: [f32; 3] = [10.0, -20.0, 30.0];

    fn sphere(i: u32, n: u32, radius: f32, centre: [f32; 3]) -> [f32; 3] {
        let z = 1.0 - 2.0 * (i as f32 + 0.5) / n as f32;
        let r = (1.0 - z * z).sqrt();
        let a = i as f32 * 2.399_963;
        [
            centre[0] + radius * r * a.cos(),
            centre[1] + radius * r * a.sin(),
            centre[2] + radius * z,
        ]
    }

    fn mag_run(sample: impl Fn(u32) -> [f32; 3]) -> MagOutcome {
        let mut cal = MagCal::new();
        for i in 0..3_100u32 {
            cal.push(i, 1_000_000 + i as u64 * 10_000, sample(i));
        }
        cal.outcome()
    }

    #[test]
    fn a_full_rotation_gives_the_centre_and_passes() {
        let out = mag_run(|i| sphere(i, 3_000, 50.0, CENTRE));
        let MagOutcome::Done(fit) = out else {
            panic!("{out:?}");
        };
        assert!(close(fit.offset_ut, CENTRE, 0.5), "{fit:?}");
        assert!(close(fit.radius_ut, [50.0; 3], 0.5), "{fit:?}");
    }

    #[test]
    fn the_result_is_the_same_with_offsets_already_in_force() {
        let run = |off: [f32; 3]| {
            mag_run(|i| {
                let raw = sphere(i, 3_000, 50.0, CENTRE);
                mag_raw_ut(sub(raw, off), off)
            })
        };
        let (MagOutcome::Done(none), MagOutcome::Done(some)) =
            (run([0.0; 3]), run([3.0, -4.0, 5.0]))
        else {
            panic!();
        };
        assert!(close(none.offset_ut, some.offset_ut, 1e-4));
        assert!(close(none.offset_ut, CENTRE, 0.5));
    }

    #[test]
    fn a_vehicle_at_rest_is_not_rotated() {
        let out = mag_run(|i| {
            let n = if i % 2 == 0 { 0.5 } else { -0.5 };
            [CENTRE[0] + n, CENTRE[1] - n, CENTRE[2] + n]
        });
        let MagOutcome::Failed(Failure::NotRotated, Some(fit)) = out else {
            panic!("{out:?}");
        };
        assert!(fit.radius_ut.iter().all(|r| *r <= 1.0), "{fit:?}");
    }

    #[test]
    fn a_rotation_about_one_axis_is_not_rotated() {
        let out = mag_run(|i| {
            let a = i as f32 * 0.1;
            [
                CENTRE[0] + 50.0 * a.cos(),
                CENTRE[1] + 50.0 * a.sin(),
                CENTRE[2],
            ]
        });
        let MagOutcome::Failed(Failure::NotRotated, Some(fit)) = out else {
            panic!("{out:?}");
        };
        assert!(fit.radius_ut[2] < 1.0 && fit.radius_ut[0] > 40.0, "{fit:?}");
    }

    #[test]
    fn the_radius_bounds_are_ardupilots_and_exclusive() {
        let run = |r: f32| {
            mag_run(|i| match i % 4 {
                0 => [CENTRE[0] - r, CENTRE[1], CENTRE[2]],
                1 => [CENTRE[0] + r, CENTRE[1], CENTRE[2]],
                2 => [CENTRE[0], CENTRE[1] + 50.0, CENTRE[2] - 50.0],
                _ => [CENTRE[0], CENTRE[1] - 50.0, CENTRE[2] + 50.0],
            })
        };
        assert!(matches!(run(15.2), MagOutcome::Done(_)));
        assert!(matches!(run(94.8), MagOutcome::Done(_)));
        for r in [14.8, 15.0, 95.0, 95.2] {
            assert!(
                matches!(run(r), MagOutcome::Failed(Failure::NotRotated, Some(_))),
                "{r}"
            );
        }
    }

    #[test]
    fn an_offset_beyond_the_parameter_range_fails() {
        let run = |x: f32| mag_run(|i| sphere(i, 3_000, 50.0, [x, 0.0, 0.0]));
        assert!(matches!(run(199.0), MagOutcome::Done(_)));
        assert!(matches!(
            run(201.0),
            MagOutcome::Failed(Failure::OffsetOutOfRange, Some(_))
        ));
    }

    #[test]
    fn the_clock_is_the_sample_time_and_the_first_sample_starts_it() {
        let mut cal = MagCal::new();
        cal.push(0, 5_000_000, CENTRE);
        assert_eq!(cal.percent(), 0);
        assert_eq!(cal.outcome(), MagOutcome::Running);
        cal.push(1, 20_000_000, CENTRE);
        assert_eq!(cal.percent(), 50);
        cal.push(2, 5_000_000 + MAG_DURATION_US - 1, CENTRE);
        assert_eq!(cal.outcome(), MagOutcome::Running);
        cal.push(3, 5_000_000 + MAG_DURATION_US, CENTRE);
        assert_eq!(cal.percent(), 100);
        assert!(matches!(
            cal.outcome(),
            MagOutcome::Failed(Failure::NotRotated, _)
        ));
    }

    #[test]
    fn a_repeated_mag_seq_is_counted_once() {
        let mut cal = MagCal::new();
        cal.push(7, 0, [1.0, 1.0, 1.0]);
        cal.push(7, 29_000_000, [100.0, 100.0, 100.0]);
        assert_eq!(cal.percent(), 0);
        cal.push(8, 29_000_000, [-1.0, -1.0, -1.0]);
        assert_eq!(cal.percent(), 96);
        cal.push(8, MAG_DURATION_US + 1, [100.0, 100.0, 100.0]);
        cal.push(9, MAG_DURATION_US + 1, [100.0, 100.0, 100.0]);
        let MagOutcome::Failed(Failure::NotRotated, Some(fit)) = cal.outcome() else {
            panic!();
        };
        assert_eq!(fit.radius_ut, [1.0; 3]);
        assert_eq!(fit.offset_ut, [0.0; 3]);
    }

    #[test]
    fn a_cancelled_mag_run_gives_no_offset() {
        let mut cal = MagCal::new();
        for i in 0..1_000u32 {
            cal.push(i, i as u64 * 10_000, sphere(i, 3_000, 50.0, CENTRE));
        }
        cal.cancel();
        for i in 1_000..3_100u32 {
            cal.push(i, i as u64 * 10_000, sphere(i, 3_000, 50.0, CENTRE));
        }
        assert_eq!(cal.outcome(), MagOutcome::Failed(Failure::Cancelled, None));
    }

    #[test]
    fn accel_converges_on_the_length_of_the_difference_and_offsets_the_mean_of_the_two_averages() {
        let drive = |step: [f32; 3]| {
            let mut cal = AccelCal::new(BODY_GRAVITY_MPS2);
            for seq in 0..(ACCEL_WINDOW * 2) {
                let w = (seq / ACCEL_WINDOW) as f32;
                cal.push(seq, [w * step[0], w * step[1], -GRAVITY_MPS2 + w * step[2]]);
            }
            cal
        };
        let near = drive([0.028, 0.028, 0.028]);
        assert_eq!(near.percent(), 100);
        let Some(Ok(offset)) = near.result_mps2() else {
            panic!("{:?}", near.result_mps2());
        };
        assert!(close(offset, [0.014; 3], 1e-4), "{offset:?}");
        let far = drive([0.03, 0.03, 0.03]);
        assert_eq!(far.result_mps2(), None);
        assert_eq!(far.windows(), 2);
        assert_eq!(far.percent(), 10);
    }

    #[test]
    fn the_accel_offset_limit_is_per_axis_and_inclusive_at_gravity() {
        let run = |sample: [f32; 3]| {
            let mut cal = AccelCal::new(BODY_GRAVITY_MPS2);
            for seq in 0..(2 * ACCEL_WINDOW) {
                cal.push(seq, sample);
            }
            cal.result_mps2()
        };
        assert_eq!(
            run([0.0, 0.0, 0.0]),
            Some(Ok([0.0, 0.0, GRAVITY_MPS2]))
        );
        for axis in 0..3 {
            for (excess, ok) in [(GRAVITY_MPS2 - 0.01, true), (GRAVITY_MPS2 + 0.01, false)] {
                for sign in [1.0, -1.0] {
                    let mut sample = BODY_GRAVITY_MPS2;
                    sample[axis] += sign * excess;
                    let result = run(sample);
                    if ok {
                        assert!(matches!(result, Some(Ok(_))), "{axis} {sign} {result:?}");
                    } else {
                        assert_eq!(
                            result,
                            Some(Err(Failure::OffsetTooLarge)),
                            "{axis} {sign}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn gyro_samples_beyond_the_count_are_ignored() {
        let mut g = GyroCal::new();
        for seq in 0..GYRO_SAMPLES {
            g.push(seq, BIAS);
        }
        let done = g.result_rads();
        assert!(matches!(done, Some(Ok(_))));
        for seq in GYRO_SAMPLES..(GYRO_SAMPLES + 100) {
            g.push(seq, [1.0, 1.0, 1.0]);
        }
        assert_eq!(g.count(), GYRO_SAMPLES);
        assert_eq!(g.result_rads(), done);
        assert_eq!(g.percent(), 100);
    }

    #[test]
    fn stats_are_zero_without_samples_and_variance_is_zero_below_two() {
        let mut s = Stats3::new();
        assert_eq!(s.count(), 0);
        assert_eq!(s.mean_any(), [0.0; 3]);
        s.push([1.0, 2.0, 3.0]);
        assert_eq!(s.variance_any(), [0.0; 3]);
        assert_eq!(s.mean_any(), [1.0, 2.0, 3.0]);
        assert_eq!(sqrt_any(0.0), 0.0);
    }

    #[test]
    fn a_seq_is_fresh_unless_it_was_the_one_just_before() {
        let mut f = Fresh::default();
        assert!(f.take(7));
        assert!(!f.take(7));
        assert!(f.take(8));
        assert!(f.take(7));
    }

    #[test]
    fn run_progress_is_the_slowest_imu_in_the_run_and_any_failure_fails_the_run() {
        let mut run = Run::start(Kind::Gyro, [true, true], Rotation::None).unwrap();
        for seq in 0..50 {
            run.push(0, seq, BIAS, [0.0; 3]);
        }
        for seq in 0..100 {
            run.push(1, seq, BIAS, [0.0; 3]);
        }
        assert_eq!(run.percent(), 40);
        let mut run = Run::start(Kind::Gyro, [false, true], Rotation::None).unwrap();
        for seq in 0..25 {
            run.push(1, seq, BIAS, [0.0; 3]);
        }
        assert_eq!(run.percent(), 20);
        let mut run = Run::start(Kind::Gyro, [true, true], Rotation::None).unwrap();
        for seq in 0..GYRO_SAMPLES {
            let x = if seq % 2 == 0 { 0.2 } else { -0.2 };
            run.push(1, seq, [x, 0.0, 0.0], [0.0; 3]);
        }
        assert_eq!(run.outcome(), Outcome::Failed(Failure::Moving, Some(1)));
    }

    #[test]
    fn the_compass_offset_limit_applies_to_every_axis() {
        for axis in 0..3 {
            for (x, ok) in [(199.0, true), (201.0, false), (-199.0, true), (-201.0, false)] {
                let mut centre = [0.0; 3];
                centre[axis] = x;
                let out = mag_run(|i| sphere(i, 3_000, 50.0, centre));
                if ok {
                    assert!(matches!(out, MagOutcome::Done(_)), "{axis} {x} {out:?}");
                } else {
                    assert!(
                        matches!(out, MagOutcome::Failed(Failure::OffsetOutOfRange, Some(_))),
                        "{axis} {x} {out:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_test_mount_is_its_own_inverse_and_the_test_board_is_not() {
        let v = [0.3, -1.7, 2.9];
        assert_eq!(MOUNT.rotate_any(MOUNT.rotate_any(v)), v);
        assert_ne!(Rotation::Yaw90.rotate_any(Rotation::Yaw90.rotate_any(v)), v);
    }
}
