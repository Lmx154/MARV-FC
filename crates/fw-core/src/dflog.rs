pub const HEAD1: u8 = 0xA3;
pub const HEAD2: u8 = 0x95;
pub const HEADER_LEN: usize = 3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RecordDef {
    pub type_id: u8,
    pub name: &'static str,
    pub format: &'static str,
    pub columns: &'static str,
    pub length: u8,
}

const fn char_size(c: u8) -> usize {
    match c {
        b'B' => 1,
        b'H' | b'h' | b'c' => 2,
        b'i' | b'I' | b'e' | b'f' | b'L' | b'n' => 4,
        b'Q' => 8,
        b'N' => 16,
        b'Z' => 64,
        _ => 0,
    }
}

const fn record_len(format: &str) -> usize {
    let mut rest = format.as_bytes();
    let mut len = HEADER_LEN;
    while let [c, tail @ ..] = rest {
        let size = char_size(*c);
        if size == 0 {
            return 0;
        }
        len += size;
        rest = tail;
    }
    len
}

const fn def(
    type_id: u8,
    name: &'static str,
    format: &'static str,
    columns: &'static str,
) -> RecordDef {
    let len = record_len(format);
    assert!(len > HEADER_LEN && len <= 255, "bad format string");
    assert!(name.len() <= 4, "name over 4 bytes");
    assert!(format.len() <= 16, "format over 16 bytes");
    assert!(columns.len() <= 64, "columns over 64 bytes");
    RecordDef {
        type_id,
        name,
        format,
        columns,
        length: len as u8,
    }
}

pub const ID_FMT: u8 = 128;
pub const ID_PARM: u8 = 129;
pub const ID_MSG: u8 = 130;
pub const ID_IMU: u8 = 131;
pub const ID_BARO: u8 = 132;
pub const ID_MAG: u8 = 133;
pub const ID_GPS: u8 = 134;
pub const ID_BAT: u8 = 135;
pub const ID_RCIN: u8 = 136;
pub const ID_DEV: u8 = 137;
pub const ID_DSF: u8 = 138;
pub const ID_NAV: u8 = 139;
pub const ID_SETP: u8 = 140;
pub const ID_DMD: u8 = 141;
pub const ID_MOT: u8 = 142;
pub const ID_ESC: u8 = 143;
pub const ID_RCS: u8 = 144;
pub const ID_FDS: u8 = 145;
pub const ID_GPA: u8 = 146;
pub const ID_NKF1: u8 = 147;
pub const ID_NKF2: u8 = 148;
pub const ID_NKI: u8 = 149;
pub const ID_MODE: u8 = 150;
pub const ID_SPN: u8 = 151;
pub const ID_GPV: u8 = 152;
pub const ID_PPS: u8 = 153;
pub const ID_PIDT: u8 = 154;
pub const ID_NTCH: u8 = 155;
pub const ID_BFS: u8 = 157;
pub const ID_RCL: u8 = 158;
pub const ID_HREF: u8 = 161;
pub const ID_HADP: u8 = 162;
pub const ID_CLK: u8 = 163;
pub const ID_EXC: u8 = 164;

pub const FMT: RecordDef = def(ID_FMT, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns");
pub const PARM: RecordDef = def(ID_PARM, "PARM", "QNff", "TimeUS,Name,Value,Default");
pub const MSG: RecordDef = def(ID_MSG, "MSG", "QZ", "TimeUS,Message");
pub const IMU: RecordDef = def(
    ID_IMU,
    "IMU",
    "QBfffffffBh",
    "TimeUS,I,GyrX,GyrY,GyrZ,AccX,AccY,AccZ,T,Src,EdgDt",
);
pub const BARO: RecordDef = def(ID_BARO, "BARO", "QBfc", "TimeUS,I,Press,Temp");
pub const MAG: RecordDef = def(ID_MAG, "MAG", "QBhhh", "TimeUS,I,MagX,MagY,MagZ");
pub const GPS: RecordDef = def(
    ID_GPS,
    "GPS",
    "QBBIHBcLLeff",
    "TimeUS,I,Status,GMS,GWk,NSats,HDop,Lat,Lng,Alt,Spd,GCrs",
);
pub const BAT: RecordDef = def(ID_BAT, "BAT", "QBff", "TimeUS,Inst,Volt,Curr");
pub const RCIN: RecordDef = def(
    ID_RCIN,
    "RCIN",
    "QHHHHHHHHHHHHHH",
    "TimeUS,C1,C2,C3,C4,C5,C6,C7,C8,C9,C10,C11,C12,C13,C14",
);
pub const DEV: RecordDef = def(
    ID_DEV,
    "DEV",
    "QBBBIIIHHH",
    "TimeUS,Id,State,Err,Smp,Errs,TOs,Rec,Att,Ovf",
);
pub const DSF: RecordDef = def(ID_DSF, "DSF", "QIHIIII", "TimeUS,Dp,Blk,Bytes,FMn,FMx,FAv");
pub const NAV: RecordDef = def(
    ID_NAV,
    "NAV",
    "QfffffffB",
    "TimeUS,Q1,Q2,Q3,Q4,GX,GY,GZ,Vld",
);
pub const SETP: RecordDef = def(
    ID_SETP,
    "SETP",
    "QBffffffff",
    "TimeUS,K,Q1,Q2,Q3,Q4,RX,RY,RZ,Thr",
);
pub const DMD: RecordDef = def(ID_DMD, "DMD", "QBffffB", "TimeUS,Ok,Thr,TX,TY,TZ,Sat");
pub const MOT: RecordDef = def(
    ID_MOT,
    "MOT",
    "QBBHHHHHHHH",
    "TimeUS,Arm,Mode,A0,A1,A2,A3,C0,C1,C2,C3",
);
pub const ESC: RecordDef = def(
    ID_ESC,
    "ESC",
    "QIIIIccccBBBBBH",
    "TimeUS,E0,E1,E2,E3,V0,V1,V2,V3,T0,T1,T2,T3,Fl,XDly",
);
pub const RCS: RecordDef = def(ID_RCS, "RCS", "QffffB", "TimeUS,R,P,T,Y,Arm");
pub const FDS: RecordDef = def(ID_FDS, "FDS", "QII", "TimeUS,Dp,FMn");
pub const GPA: RecordDef = def(ID_GPA, "GPA", "QBcffH", "TimeUS,I,VDop,HAcc,VAcc,Delta");
pub const GPV: RecordDef = def(
    ID_GPV,
    "GPV",
    "QBiiiIIH",
    "TimeUS,I,VelN,VelE,VelD,GMS,Spd,Hdg",
);
pub const PPS: RecordDef = def(ID_PPS, "PPS", "QQiII", "TimeUS,Edge,Dly,N,Unp");

pub const PIDT: RecordDef = def(
    ID_PIDT,
    "PIDT",
    "Qffffffffffff",
    "TimeUS,TarX,PX,IX,DX,TarY,PY,IY,DY,TarZ,PZ,IZ,DZ",
);
pub const NTCH: RecordDef = def(
    ID_NTCH,
    "NTCH",
    "QfffffffB",
    "TimeUS,GX,GY,GZ,F0,F1,F2,F3,On",
);

pub const BFS: RecordDef = def(ID_BFS, "BFS", "QBBfB", "TimeUS,Level,Act,Volt,Cells");
pub const RCL: RecordDef = def(ID_RCL, "RCL", "QBIIIIIIII", "TimeUS,Mode,Stk,Lnk,Rad,Rx,Crc,Gar,Uer,Hb");
pub const HREF: RecordDef = def(ID_HREF, "HREF", "QfBBfffH", "TimeUS,RefN,Src,Lrn,MinN,MaxN,ThrMaxG,Lvl");
pub const HADP: RecordDef = def(ID_HADP, "HADP", "QffHff", "TimeUS,OldN,NewN,NewLvl,Secs,HgtM");
pub const CLK: RecordDef = def(
    ID_CLK,
    "CLK",
    "QBQiiIIIIIIIiBI",
    "TimeUS,St,Top,Rate,Res,Tow,Acc,RjW,RjL,RjA,RjT,TpTow,QErr,TpF,TA",
);

pub const EXC: RecordDef = def(ID_EXC, "EXC", "QBBf", "TimeUS,Ax,St,Val");

pub const NKF1: RecordDef = def(
    ID_NKF1,
    "NKF1",
    "QBffffffffffB",
    "TimeUS,I,Q1,Q2,Q3,Q4,VN,VE,VD,PN,PE,PD,Vld",
);
pub const NKF2: RecordDef = def(
    ID_NKF2,
    "NKF2",
    "QBffffffffffff",
    "TimeUS,I,GBX,GBY,GBZ,ABX,ABY,ABZ,STlt,SHdg,SVne,SVd,SPne,SPd",
);
pub const NKI: RecordDef = def(ID_NKI, "NKI", "QBBffB", "TimeUS,I,Src,Inn,Var,Ok");

pub const MODE: RecordDef = def(ID_MODE, "MODE", "QBB", "TimeUS,Sel,Eff");
pub const SPN: RecordDef = def(
    ID_SPN,
    "SPN",
    "Qfffffff",
    "TimeUS,PN,PE,PD,VN,VE,VD,Hdg",
);

pub const TYPES: [RecordDef; 34] = [
    FMT, PARM, MSG, IMU, BARO, MAG, GPS, BAT, RCIN, DEV, DSF, NAV, SETP, DMD, MOT, ESC, RCS, FDS,
    GPA, GPV, NKF1, NKF2, NKI, MODE, SPN, PPS, PIDT, NTCH, BFS, RCL, HREF, HADP, CLK, EXC,
];

pub const HEADER_SEQUENCE_LEN: usize = TYPES.len() * FMT.length as usize;

pub const FLIGHT_TYPES: [RecordDef; 6] = [NAV, SETP, DMD, MOT, PIDT, NTCH];

const _: () = {
    let mut rest = TYPES.as_slice();
    while let [def, tail @ ..] = rest {
        assert!(def.type_id != 156);
        let mut others = tail;
        while let [other, more @ ..] = others {
            assert!(other.type_id != def.type_id, "a record id used twice");
            assert!(!other.name.eq_ignore_ascii_case(def.name), "a record name used twice");
            others = more;
        }
        rest = tail;
    }
};

struct Writer<'a> {
    buf: &'a mut [u8],
    pos: usize,
}

impl<'a> Writer<'a> {
    fn start(buf: &'a mut [u8], def: &RecordDef) -> Option<Self> {
        if buf.len() < usize::from(def.length) {
            return None;
        }
        let mut w = Writer { buf, pos: 0 };
        w.bytes(&[HEAD1, HEAD2, def.type_id]);
        Some(w)
    }

    fn bytes(&mut self, src: &[u8]) {
        if let Some(dst) = self.buf.get_mut(self.pos..self.pos + src.len()) {
            dst.copy_from_slice(src);
        }
        self.pos += src.len();
    }

    fn u8(&mut self, v: u8) {
        self.bytes(&[v]);
    }

    fn u16(&mut self, v: u16) {
        self.bytes(&v.to_le_bytes());
    }

    fn i16(&mut self, v: i16) {
        self.bytes(&v.to_le_bytes());
    }

    fn u32(&mut self, v: u32) {
        self.bytes(&v.to_le_bytes());
    }

    fn i32(&mut self, v: i32) {
        self.bytes(&v.to_le_bytes());
    }

    fn u64(&mut self, v: u64) {
        self.bytes(&v.to_le_bytes());
    }

    fn f32(&mut self, v: f32) {
        self.bytes(&v.to_le_bytes());
    }

    fn text(&mut self, text: &[u8], size: usize) {
        let mut ended = false;
        for i in 0..size {
            let c = if ended {
                0
            } else {
                text.get(i).copied().unwrap_or(0)
            };
            ended = c == 0;
            self.u8(c);
        }
    }
}

pub fn fmt_record(def: &RecordDef, out: &mut [u8]) -> usize {
    let Some(mut w) = Writer::start(out, &FMT) else {
        return 0;
    };
    w.u8(def.type_id);
    w.u8(def.length);
    w.text(def.name.as_bytes(), 4);
    w.text(def.format.as_bytes(), 16);
    w.text(def.columns.as_bytes(), 64);
    w.pos
}

pub fn write_header(out: &mut [u8]) -> usize {
    if out.len() < HEADER_SEQUENCE_LEN {
        return 0;
    }
    let mut at = 0;
    for def in &TYPES {
        let Some(rest) = out.get_mut(at..) else {
            return 0;
        };
        at += fmt_record(def, rest);
    }
    at
}

pub fn encode_parm(out: &mut [u8], time_us: u64, name: &[u8], value_any: f32, default_any: f32) -> usize {
    let Some(mut w) = Writer::start(out, &PARM) else {
        return 0;
    };
    w.u64(time_us);
    w.text(name, 16);
    w.f32(value_any);
    w.f32(default_any);
    w.pos
}

pub fn encode_msg(out: &mut [u8], time_us: u64, text: &[u8]) -> usize {
    let Some(mut w) = Writer::start(out, &MSG) else {
        return 0;
    };
    w.u64(time_us);
    w.text(text, 64);
    w.pos
}

pub fn encode_imu(
    out: &mut [u8],
    time_us: u64,
    inst: u8,
    gyro_rad_s: [f32; 3],
    accel_mps2: [f32; 3],
    temp_c: f32,
    src: u8,
    edge_minus_wake_us: i32,
) -> usize {
    let Some(mut w) = Writer::start(out, &IMU) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(inst);
    for v in gyro_rad_s.into_iter().chain(accel_mps2) {
        w.f32(v);
    }
    w.f32(temp_c);
    w.u8(src);
    w.i16(edge_minus_wake_us.clamp(i32::from(i16::MIN), i32::from(i16::MAX)) as i16);
    w.pos
}

fn centi(v: f32) -> i32 {
    let scaled = v * 100.0;
    (if scaled < 0.0 {
        scaled - 0.5
    } else {
        scaled + 0.5
    }) as i32
}

pub fn encode_baro(out: &mut [u8], time_us: u64, inst: u8, press_pa: f32, temp_c: f32) -> usize {
    let Some(mut w) = Writer::start(out, &BARO) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(inst);
    w.f32(press_pa);
    let c = centi(temp_c).clamp(i32::from(i16::MIN), i32::from(i16::MAX));
    w.i16(c as i16);
    w.pos
}

pub fn encode_mag(out: &mut [u8], time_us: u64, inst: u8, field_mgauss: [i16; 3]) -> usize {
    let Some(mut w) = Writer::start(out, &MAG) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(inst);
    for v in field_mgauss {
        w.i16(v);
    }
    w.pos
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Gps {
    pub inst: u8,
    pub status: u8,
    pub gms: u32,
    pub gwk: u16,
    pub nsats: u8,
    pub hdop_x100: u16,
    pub lat_e7: i32,
    pub lng_e7: i32,
    pub alt_cm: i32,
    pub speed_mps: f32,
    pub course_deg: f32,
}

pub fn encode_gps(out: &mut [u8], time_us: u64, g: &Gps) -> usize {
    let Some(mut w) = Writer::start(out, &GPS) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(g.inst);
    w.u8(g.status);
    w.u32(g.gms);
    w.u16(g.gwk);
    w.u8(g.nsats);
    w.i16(i16::try_from(g.hdop_x100).unwrap_or(i16::MAX));
    w.i32(g.lat_e7);
    w.i32(g.lng_e7);
    w.i32(g.alt_cm);
    w.f32(g.speed_mps);
    w.f32(g.course_deg);
    w.pos
}

pub fn encode_bat(out: &mut [u8], time_us: u64, inst: u8, volt_v: f32, curr_a: f32) -> usize {
    let Some(mut w) = Writer::start(out, &BAT) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(inst);
    w.f32(volt_v);
    w.f32(curr_a);
    w.pos
}

pub fn encode_rcin(out: &mut [u8], time_us: u64, channels_us: &[u16; 14]) -> usize {
    let Some(mut w) = Writer::start(out, &RCIN) else {
        return 0;
    };
    w.u64(time_us);
    for &c in channels_us {
        w.u16(c);
    }
    w.pos
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Dev {
    pub id: u8,
    pub state: u8,
    pub err: u8,
    pub samples: u32,
    pub errors: u32,
    pub timeouts: u32,
    pub recoveries: u16,
    pub attempts: u16,
    pub overflows: u16,
}

pub fn encode_dev(out: &mut [u8], time_us: u64, d: &Dev) -> usize {
    let Some(mut w) = Writer::start(out, &DEV) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(d.id);
    w.u8(d.state);
    w.u8(d.err);
    w.u32(d.samples);
    w.u32(d.errors);
    w.u32(d.timeouts);
    w.u16(d.recoveries);
    w.u16(d.attempts);
    w.u16(d.overflows);
    w.pos
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Dsf {
    pub dropped: u32,
    pub blocks: u32,
    pub bytes: u32,
    pub free_min: u32,
    pub free_max: u32,
    pub free_avg: u32,
}

pub fn encode_dsf(out: &mut [u8], time_us: u64, d: &Dsf) -> usize {
    let Some(mut w) = Writer::start(out, &DSF) else {
        return 0;
    };
    w.u64(time_us);
    w.u32(d.dropped);
    w.u16((d.blocks & 0xFFFF) as u16);
    w.u32(d.bytes);
    w.u32(d.free_min);
    w.u32(d.free_max);
    w.u32(d.free_avg);
    w.pos
}

pub fn encode_nav(
    out: &mut [u8],
    time_us: u64,
    attitude_quat: [f32; 4],
    rates_rads: [f32; 3],
    valid: u8,
) -> usize {
    let Some(mut w) = Writer::start(out, &NAV) else {
        return 0;
    };
    w.u64(time_us);
    for v in attitude_quat.into_iter().chain(rates_rads) {
        w.f32(v);
    }
    w.u8(valid);
    w.pos
}

pub fn encode_setp(
    out: &mut [u8],
    time_us: u64,
    kind: u8,
    attitude_quat: [f32; 4],
    rates_rads: [f32; 3],
    thrust_n: f32,
) -> usize {
    let Some(mut w) = Writer::start(out, &SETP) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(kind);
    for v in attitude_quat.into_iter().chain(rates_rads) {
        w.f32(v);
    }
    w.f32(thrust_n);
    w.pos
}

pub fn encode_dmd(
    out: &mut [u8],
    time_us: u64,
    ok: bool,
    thrust_n: f32,
    torque_nm: [f32; 3],
    saturation: u8,
) -> usize {
    let Some(mut w) = Writer::start(out, &DMD) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(u8::from(ok));
    w.f32(thrust_n);
    for v in torque_nm {
        w.f32(v);
    }
    w.u8(saturation);
    w.pos
}

pub fn encode_mot(
    out: &mut [u8],
    time_us: u64,
    armed: bool,
    mode: u8,
    levels: [u16; 4],
    command: [u16; 4],
) -> usize {
    let Some(mut w) = Writer::start(out, &MOT) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(u8::from(armed));
    w.u8(mode);
    for v in levels.into_iter().chain(command) {
        w.u16(v);
    }
    w.pos
}

pub fn encode_pidt(
    out: &mut [u8],
    time_us: u64,
    target_rads: [f32; 3],
    p_nm: [f32; 3],
    i_nm: [f32; 3],
    d_nm: [f32; 3],
) -> usize {
    let Some(mut w) = Writer::start(out, &PIDT) else {
        return 0;
    };
    w.u64(time_us);
    for ((t, p), (i, d)) in target_rads.into_iter().zip(p_nm).zip(i_nm.into_iter().zip(d_nm)) {
        for v in [t, p, i, d] {
            w.f32(v);
        }
    }
    w.pos
}

pub fn encode_ntch(
    out: &mut [u8],
    time_us: u64,
    rate_rads: [f32; 3],
    f1_hz: [f32; 4],
    on: bool,
) -> usize {
    let Some(mut w) = Writer::start(out, &NTCH) else {
        return 0;
    };
    w.u64(time_us);
    for v in rate_rads.into_iter().chain(f1_hz) {
        w.f32(v);
    }
    w.u8(u8::from(on));
    w.pos
}

pub fn encode_esc(
    out: &mut [u8],
    time_us: u64,
    erpm: [u32; 4],
    volts_cv: [i16; 4],
    temp_c: [u8; 4],
    flags: u8,
    step_delay_us: u16,
) -> usize {
    let Some(mut w) = Writer::start(out, &ESC) else {
        return 0;
    };
    w.u64(time_us);
    for v in erpm {
        w.u32(v);
    }
    for v in volts_cv {
        w.i16(v);
    }
    for v in temp_c {
        w.u8(v);
    }
    w.u8(flags);
    w.u16(step_delay_us);
    w.pos
}

pub fn encode_rcs(out: &mut [u8], time_us: u64, sticks_norm: [f32; 4], armed: bool) -> usize {
    let Some(mut w) = Writer::start(out, &RCS) else {
        return 0;
    };
    w.u64(time_us);
    for v in sticks_norm {
        w.f32(v);
    }
    w.u8(u8::from(armed));
    w.pos
}

pub fn encode_fds(out: &mut [u8], time_us: u64, dropped: u32, free_min: u32) -> usize {
    let Some(mut w) = Writer::start(out, &FDS) else {
        return 0;
    };
    w.u64(time_us);
    w.u32(dropped);
    w.u32(free_min);
    w.pos
}

pub fn encode_gpa(
    out: &mut [u8],
    time_us: u64,
    vdop_x100: u16,
    lat_std_mm: Option<u32>,
    lon_std_mm: Option<u32>,
    alt_std_mm: Option<u32>,
    delta_ms: u32,
) -> usize {
    let Some(mut w) = Writer::start(out, &GPA) else {
        return 0;
    };
    let hacc_m = match (lat_std_mm, lon_std_mm) {
        (Some(lat), Some(lon)) => {
            let (lat, lon) = (lat as f32, lon as f32);
            crate::calib::sqrt_any(lat * lat + lon * lon) / 1000.0
        }
        _ => f32::NAN,
    };
    let vacc_m = alt_std_mm.map_or(f32::NAN, |a| a as f32 / 1000.0);
    w.u64(time_us);
    w.u8(0);
    w.i16(i16::try_from(vdop_x100).unwrap_or(i16::MAX));
    w.f32(hacc_m);
    w.f32(vacc_m);
    w.u16(u16::try_from(delta_ms).unwrap_or(u16::MAX));
    w.pos
}

pub fn encode_gpv(
    out: &mut [u8],
    time_us: u64,
    vel_ned_mm_s: [i32; 3],
    tow_ms: u32,
    speed_mm_s: u32,
    heading_cdeg: u16,
) -> usize {
    let Some(mut w) = Writer::start(out, &GPV) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(0);
    for v in vel_ned_mm_s {
        w.i32(v);
    }
    w.u32(tow_ms);
    w.u32(speed_mm_s);
    w.u16(heading_cdeg);
    w.pos
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Rcl {
    pub mode: u8,
    pub sticks: u32,
    pub link_reports: u32,
    pub radio_reports: u32,
    pub rx_bytes: u32,
    pub crc_errors: u32,
    pub garbage_bytes: u32,
    pub uart_errors: u32,
    pub heartbeat_age_ms: u32,
}

pub fn encode_rcl(out: &mut [u8], time_us: u64, d: &Rcl) -> usize {
    let Some(mut w) = Writer::start(out, &RCL) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(d.mode);
    w.u32(d.sticks);
    w.u32(d.link_reports);
    w.u32(d.radio_reports);
    w.u32(d.rx_bytes);
    w.u32(d.crc_errors);
    w.u32(d.garbage_bytes);
    w.u32(d.uart_errors);
    w.u32(d.heartbeat_age_ms);
    w.pos
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Href {
    pub ref_n: f32,
    pub source: u8,
    pub learn: u8,
    pub min_n: f32,
    pub max_n: f32,
    pub thr_max_g: f32,
    pub level: u16,
}

pub fn encode_href(out: &mut [u8], time_us: u64, f: &Href) -> usize {
    let Some(mut w) = Writer::start(out, &HREF) else {
        return 0;
    };
    w.u64(time_us);
    w.f32(f.ref_n);
    w.u8(f.source);
    w.u8(f.learn);
    for v in [f.min_n, f.max_n, f.thr_max_g] {
        w.f32(v);
    }
    w.u16(f.level);
    w.pos
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Hadp {
    pub old_n: f32,
    pub new_n: f32,
    pub new_level: u16,
    pub secs_s: f32,
    pub height_m: f32,
}

pub fn encode_hadp(out: &mut [u8], time_us: u64, f: &Hadp) -> usize {
    let Some(mut w) = Writer::start(out, &HADP) else {
        return 0;
    };
    w.u64(time_us);
    w.f32(f.old_n);
    w.f32(f.new_n);
    w.u16(f.new_level);
    w.f32(f.secs_s);
    w.f32(f.height_m);
    w.pos
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Clk {
    pub state: u8,
    pub top_board_ns: u64,
    pub rate_ppt: i32,
    pub residual_ns: i32,
    pub top_tow_s: u32,
    pub accepted: u32,
    pub rejected_window: u32,
    pub rejected_label: u32,
    pub rejected_tacc: u32,
    pub rejected_time: u32,
    pub tp_tow_ms: u32,
    pub q_err_ps: i32,
    pub tp_flags: u8,
    pub t_acc_ns: u32,
}

pub fn encode_clk(out: &mut [u8], time_us: u64, c: &Clk) -> usize {
    let Some(mut w) = Writer::start(out, &CLK) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(c.state);
    w.u64(c.top_board_ns);
    w.i32(c.rate_ppt);
    w.i32(c.residual_ns);
    for v in [
        c.top_tow_s,
        c.accepted,
        c.rejected_window,
        c.rejected_label,
        c.rejected_tacc,
        c.rejected_time,
        c.tp_tow_ms,
    ] {
        w.u32(v);
    }
    w.i32(c.q_err_ps);
    w.u8(c.tp_flags);
    w.u32(c.t_acc_ns);
    w.pos
}

pub fn encode_exc(out: &mut [u8], time_us: u64, ax: u8, st: u8, val_any: f32) -> usize {
    let Some(mut w) = Writer::start(out, &EXC) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(ax);
    w.u8(st);
    w.f32(val_any);
    w.pos
}

pub fn encode_pps(out: &mut [u8], time_us: u64, edge_us: u64, latency_us: i32, pulses: u32, unpaired: u32) -> usize {
    let Some(mut w) = Writer::start(out, &PPS) else {
        return 0;
    };
    w.u64(time_us);
    w.u64(edge_us);
    w.i32(latency_us);
    w.u32(pulses);
    w.u32(unpaired);
    w.pos
}

pub fn encode_nkf1(
    out: &mut [u8],
    time_us: u64,
    inst: u8,
    attitude_quat: [f32; 4],
    velocity_mps: [f32; 3],
    position_m: [f32; 3],
    valid: u8,
) -> usize {
    let Some(mut w) = Writer::start(out, &NKF1) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(inst);
    for v in attitude_quat.into_iter().chain(velocity_mps).chain(position_m) {
        w.f32(v);
    }
    w.u8(valid);
    w.pos
}

pub fn encode_nkf2(
    out: &mut [u8],
    time_us: u64,
    inst: u8,
    gyro_bias_rads: [f32; 3],
    accel_bias_mps2: [f32; 3],
    tilt_heading_rad: [f32; 2],
    velocity_ne_d_mps: [f32; 2],
    position_ne_d_m: [f32; 2],
) -> usize {
    let Some(mut w) = Writer::start(out, &NKF2) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(inst);
    let [tilt, heading] = tilt_heading_rad;
    let [velocity_ne, velocity_d] = velocity_ne_d_mps;
    let [position_ne, position_d] = position_ne_d_m;
    let sigmas = [tilt, heading, velocity_ne, velocity_d, position_ne, position_d];
    for v in gyro_bias_rads.into_iter().chain(accel_bias_mps2).chain(sigmas) {
        w.f32(v);
    }
    w.pos
}

pub fn encode_nki(
    out: &mut [u8],
    time_us: u64,
    inst: u8,
    src: u8,
    inn_meas: f32,
    var_meas2: f32,
    ok: u8,
) -> usize {
    let Some(mut w) = Writer::start(out, &NKI) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(inst);
    w.u8(src);
    w.f32(inn_meas);
    w.f32(var_meas2);
    w.u8(ok);
    w.pos
}

pub fn encode_mode(out: &mut [u8], time_us: u64, selected: u8, effective: u8) -> usize {
    let Some(mut w) = Writer::start(out, &MODE) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(selected);
    w.u8(effective);
    w.pos
}

pub fn encode_bfs(out: &mut [u8], time_us: u64, level: u8, action: u8, volts_v: f32, cells: u8) -> usize {
    let Some(mut w) = Writer::start(out, &BFS) else {
        return 0;
    };
    w.u64(time_us);
    w.u8(level);
    w.u8(action);
    w.f32(volts_v);
    w.u8(cells);
    w.pos
}

pub fn encode_spn(
    out: &mut [u8],
    time_us: u64,
    position_m: [f32; 3],
    velocity_mps: [f32; 3],
    heading_rad: f32,
) -> usize {
    let Some(mut w) = Writer::start(out, &SPN) else {
        return 0;
    };
    w.u64(time_us);
    for v in position_m.into_iter().chain(velocity_mps) {
        w.f32(v);
    }
    w.f32(heading_rad);
    w.pos
}

pub fn gpa_delta_ms(previous_us: Option<u64>, t_us: u64) -> u32 {
    previous_us.map_or(0, |p| {
        u32::try_from(t_us.saturating_sub(p) / 1000).unwrap_or(u32::MAX)
    })
}

const fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

const GPS_EPOCH_DAYS: i64 = 3_657;
const LEAP_SECONDS: i64 = 18;
const SECONDS_PER_WEEK: i64 = 604_800;

#[must_use]
pub fn gps_week_ms(
    year: u16,
    month: u8,
    day: u8,
    hour: u8,
    minute: u8,
    second: u8,
    millis: u16,
) -> (u16, u32) {
    if !(1..=12).contains(&month)
        || !(1..=31).contains(&day)
        || hour > 23
        || minute > 59
        || second > 60
        || millis > 999
    {
        return (0, 0);
    }
    let days = days_from_civil(i64::from(year), i64::from(month), i64::from(day)) - GPS_EPOCH_DAYS;
    if days < 0 {
        return (0, 0);
    }
    let secs = days * 86_400
        + i64::from(hour) * 3_600
        + i64::from(minute) * 60
        + i64::from(second)
        + LEAP_SECONDS;
    let (Ok(week), Ok(ms)) = (
        u16::try_from(secs / SECONDS_PER_WEEK),
        u32::try_from((secs % SECONDS_PER_WEEK) * 1_000 + i64::from(millis)),
    ) else {
        return (0, 0);
    };
    (week, ms)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn cat(parts: &[&[u8]]) -> Vec<u8> {
        parts.concat()
    }

    fn one_of_each() -> Vec<(u8, Vec<u8>)> {
        let mut out = Vec::new();
        let mut b = [0u8; 256];
        let g = Gps {
            status: 3,
            ..Gps::default()
        };
        let n = fmt_record(&PARM, &mut b);
        out.push((ID_FMT, b[..n].to_vec()));
        let n = encode_parm(&mut b, 1, b"X", 1.0, 2.0);
        out.push((ID_PARM, b[..n].to_vec()));
        let n = encode_msg(&mut b, 1, b"text");
        out.push((ID_MSG, b[..n].to_vec()));
        let n = encode_imu(&mut b, 1, 1, [1.0; 3], [2.0; 3], 3.0, 0, 0);
        out.push((ID_IMU, b[..n].to_vec()));
        let n = encode_baro(&mut b, 1, 0, 1.0, 2.0);
        out.push((ID_BARO, b[..n].to_vec()));
        let n = encode_mag(&mut b, 1, 0, [1, 2, 3]);
        out.push((ID_MAG, b[..n].to_vec()));
        let n = encode_gps(&mut b, 1, &g);
        out.push((ID_GPS, b[..n].to_vec()));
        let n = encode_bat(&mut b, 1, 0, 1.0, 2.0);
        out.push((ID_BAT, b[..n].to_vec()));
        let n = encode_rcin(&mut b, 1, &[1500; 14]);
        out.push((ID_RCIN, b[..n].to_vec()));
        let n = encode_dev(&mut b, 1, &Dev::default());
        out.push((ID_DEV, b[..n].to_vec()));
        let n = encode_dsf(&mut b, 1, &Dsf::default());
        out.push((ID_DSF, b[..n].to_vec()));
        let n = encode_nav(&mut b, 1, [1.0; 4], [2.0; 3], 3);
        out.push((ID_NAV, b[..n].to_vec()));
        let n = encode_setp(&mut b, 1, 1, [1.0; 4], [2.0; 3], 3.0);
        out.push((ID_SETP, b[..n].to_vec()));
        let n = encode_dmd(&mut b, 1, true, 1.0, [2.0; 3], 3);
        out.push((ID_DMD, b[..n].to_vec()));
        let n = encode_mot(&mut b, 1, true, 1, [1; 4], [2; 4]);
        out.push((ID_MOT, b[..n].to_vec()));
        let n = encode_esc(&mut b, 1, [1; 4], [2; 4], [3; 4], 5, 6);
        out.push((ID_ESC, b[..n].to_vec()));
        let n = encode_rcs(&mut b, 1, [1.0; 4], true);
        out.push((ID_RCS, b[..n].to_vec()));
        let n = encode_fds(&mut b, 1, 1, 2);
        out.push((ID_FDS, b[..n].to_vec()));
        let n = encode_gpa(&mut b, 1, 150, Some(1), Some(2), Some(3), 4);
        out.push((ID_GPA, b[..n].to_vec()));
        let n = encode_gpv(&mut b, 1, [1, -2, 3], 4, 5, 6);
        out.push((ID_GPV, b[..n].to_vec()));
        let n = encode_nkf1(&mut b, 1, 1, [1.0; 4], [2.0; 3], [3.0; 3], 4);
        out.push((ID_NKF1, b[..n].to_vec()));
        let n = encode_nkf2(&mut b, 1, 1, [1.0; 3], [2.0; 3], [3.0; 2], [3.0; 2], [3.0; 2]);
        out.push((ID_NKF2, b[..n].to_vec()));
        let n = encode_nki(&mut b, 1, 1, 4, 1.0, 2.0, 1);
        out.push((ID_NKI, b[..n].to_vec()));
        let n = encode_mode(&mut b, 1, 2, 1);
        out.push((ID_MODE, b[..n].to_vec()));
        let n = encode_spn(&mut b, 1, [1.0; 3], [2.0; 3], 3.0);
        out.push((ID_SPN, b[..n].to_vec()));
        let n = encode_pps(&mut b, 1, 2, -3, 4, 5);
        out.push((ID_PPS, b[..n].to_vec()));
        let n = encode_pidt(&mut b, 1, [1.0; 3], [2.0; 3], [3.0; 3], [4.0; 3]);
        out.push((ID_PIDT, b[..n].to_vec()));
        let n = encode_ntch(&mut b, 1, [1.0; 3], [2.0; 4], true);
        out.push((ID_NTCH, b[..n].to_vec()));
        let n = encode_bfs(&mut b, 1, 2, 1, 13.5, 4);
        out.push((ID_BFS, b[..n].to_vec()));
        let n = encode_rcl(&mut b, 1, &Rcl { mode: 1, sticks: 2, ..Rcl::default() });
        out.push((ID_RCL, b[..n].to_vec()));
        let n = encode_href(&mut b, 1, &Href { ref_n: 9.8, source: 1, learn: 1, min_n: 4.5, max_n: 22.4, thr_max_g: 2.0, level: 642 });
        out.push((ID_HREF, b[..n].to_vec()));
        let n = encode_hadp(&mut b, 1, &Hadp { old_n: 8.96, new_n: 9.73, new_level: 642, secs_s: 12.0, height_m: 4.0 });
        out.push((ID_HADP, b[..n].to_vec()));
        let n = encode_clk(&mut b, 1, &Clk { state: 2, ..Clk::default() });
        out.push((ID_CLK, b[..n].to_vec()));
        let n = encode_exc(&mut b, 1, 1, 1, 0.16);
        out.push((ID_EXC, b[..n].to_vec()));
        out
    }

    #[test]
    fn golden_clk() {
        let mut b = [0u8; 68];
        let c = Clk {
            state: 2,
            top_board_ns: 0x0102_0304_0506_0708,
            rate_ppt: -3_000_123,
            residual_ns: 450,
            top_tow_s: 345_601,
            accepted: 11,
            rejected_window: 1,
            rejected_label: 2,
            rejected_tacc: 3,
            rejected_time: 4,
            tp_tow_ms: 345_602_000,
            q_err_ps: -1_234,
            tp_flags: 0x11,
            t_acc_ns: 1_001,
        };
        assert_eq!(encode_clk(&mut b, 9, &c), 65);
        assert_eq!(b[..3], [0xA3, 0x95, 163]);
        assert_eq!(b[3..11], 9u64.to_le_bytes());
        assert_eq!(b[11], 2);
        assert_eq!(b[12..20], 0x0102_0304_0506_0708u64.to_le_bytes());
        assert_eq!(b[20..24], (-3_000_123i32).to_le_bytes());
        assert_eq!(b[24..28], 450i32.to_le_bytes());
        assert_eq!(b[28..32], 345_601u32.to_le_bytes());
        assert_eq!(b[32..36], 11u32.to_le_bytes());
        assert_eq!(b[36..52], *cat(&[&1u32.to_le_bytes(), &2u32.to_le_bytes(), &3u32.to_le_bytes(), &4u32.to_le_bytes()]));
        assert_eq!(b[52..56], 345_602_000u32.to_le_bytes());
        assert_eq!(b[56..60], (-1_234i32).to_le_bytes());
        assert_eq!(b[60], 0x11);
        assert_eq!(b[61..65], 1_001u32.to_le_bytes());
        assert_eq!(CLK.columns.rsplit(',').next(), Some("TA"));
        assert_eq!(CLK.columns.len(), 64);
        assert_eq!(encode_clk(&mut [0x55u8; 64], 9, &c), 0);
        assert!(!FLIGHT_TYPES.iter().any(|d| d.type_id == ID_CLK), "not part of the per-step block");
    }

    #[test]
    fn q3_i1_record_length_equals_fmt_length() {
        let samples = one_of_each();
        assert_eq!(samples.len(), TYPES.len());
        let mut header = [0u8; HEADER_SEQUENCE_LEN];
        assert_eq!(write_header(&mut header), HEADER_SEQUENCE_LEN);
        for (i, def) in TYPES.iter().enumerate() {
            assert_eq!(samples[i].0, def.type_id);
            let fmt = &header[i * 89..(i + 1) * 89];
            assert_eq!(fmt[3], def.type_id);
            assert_eq!(usize::from(fmt[4]), samples[i].1.len(), "type {}", def.name);
            assert_eq!(usize::from(def.length), samples[i].1.len());
            assert_eq!(samples[i].1[..3], [HEAD1, HEAD2, def.type_id]);
            assert_eq!(
                def.columns.split(',').count(),
                def.format.len(),
                "{}",
                def.name
            );
            if def.type_id != ID_FMT {
                assert!(def.columns.starts_with("TimeUS,"));
                assert!(def.format.starts_with('Q'));
            }
            for other in &TYPES[..i] {
                assert_ne!(other.type_id, def.type_id);
                assert_ne!(other.name, def.name);
            }
        }
        let all: Vec<u8> = samples.iter().flat_map(|(_, b)| b.clone()).collect();
        let mut at = 0;
        for _ in 0..TYPES.len() {
            assert_eq!(all[at..at + 2], [HEAD1, HEAD2]);
            let t = all[at + 2];
            at += usize::from(TYPES.iter().find(|d| d.type_id == t).unwrap().length);
        }
        assert_eq!(at, all.len());
    }

    #[test]
    fn q3_i2_fmt_of_fmt_is_byte_exact() {
        let mut want = [0u8; 89];
        want[..5].copy_from_slice(&[0xA3, 0x95, 0x80, 0x80, 0x59]);
        want[5..9].copy_from_slice(&[0x46, 0x4D, 0x54, 0x00]);
        want[9..14].copy_from_slice(&[0x42, 0x42, 0x6E, 0x4E, 0x5A]);
        want[25..56].copy_from_slice(b"Type,Length,Name,Format,Columns");
        let mut got = [0xEEu8; 100];
        assert_eq!(fmt_record(&FMT, &mut got), 89);
        assert_eq!(got[..89], want);
        assert_eq!(
            got[89..],
            [0xEE; 11],
            "nothing beyond the record is touched"
        );
        assert_eq!(fmt_record(&FMT, &mut [0u8; 88]), 0);
    }

    #[test]
    fn header_sequence_is_34_fmt_records() {
        assert_eq!(TYPES.len(), 34);
        assert_eq!(HEADER_SEQUENCE_LEN, 3026);
        let mut buf = [0u8; 3036];
        assert_eq!(write_header(&mut buf), 3026);
        assert_eq!(write_header(&mut [0u8; 3025]), 0);
        for (i, def) in TYPES.iter().enumerate() {
            let rec = &buf[i * 89..(i + 1) * 89];
            assert_eq!(rec[..3], [0xA3, 0x95, 0x80]);
            assert_eq!(rec[3], def.type_id);
            assert_eq!(rec[4], def.length);
        }
        let gps = &buf[6 * 89..7 * 89];
        assert_eq!(gps[3..9], [0x86, 0x2A, b'G', b'P', b'S', 0]);
        assert_eq!(gps[9..25], *b"QBBIHBcLLeff\0\0\0\0");
        let gpv = &buf[19 * 89..20 * 89];
        assert_eq!(gpv[3..9], [0x98, 0x22, b'G', b'P', b'V', 0]);
        assert_eq!(gpv[9..25], *b"QBiiiIIH\0\0\0\0\0\0\0\0");
        assert_eq!(gpv[25..60], *b"TimeUS,I,VelN,VelE,VelD,GMS,Spd,Hdg");
        assert!(gpv[60..].iter().all(|&c| c == 0));
        let nkf1 = &buf[20 * 89..21 * 89];
        assert_eq!(nkf1[3..9], [0x93, 53, b'N', b'K', b'F', b'1']);
        assert_eq!(nkf1[9..25], *b"QBffffffffffB\0\0\0");
        assert_eq!(nkf1[25..67], *b"TimeUS,I,Q1,Q2,Q3,Q4,VN,VE,VD,PN,PE,PD,Vld");
        assert!(nkf1[67..].iter().all(|&c| c == 0));
        let nkf2 = &buf[21 * 89..22 * 89];
        assert_eq!(nkf2[3..9], [0x94, 60, b'N', b'K', b'F', b'2']);
        assert_eq!(nkf2[9..25], *b"QBffffffffffff\0\0");
        assert_eq!(nkf2[25..85], *b"TimeUS,I,GBX,GBY,GBZ,ABX,ABY,ABZ,STlt,SHdg,SVne,SVd,SPne,SPd");
        assert!(nkf2[85..].iter().all(|&c| c == 0));
        let nki = &buf[22 * 89..23 * 89];
        assert_eq!(nki[3..9], [0x95, 22, b'N', b'K', b'I', 0]);
        assert_eq!(nki[9..25], *b"QBBffB\0\0\0\0\0\0\0\0\0\0");
        assert_eq!(nki[25..48], *b"TimeUS,I,Src,Inn,Var,Ok");
        assert!(nki[48..].iter().all(|&c| c == 0));
        let mode = &buf[23 * 89..24 * 89];
        assert_eq!(mode[3..9], [0x96, 13, b'M', b'O', b'D', b'E']);
        assert_eq!(mode[9..25], *b"QBB\0\0\0\0\0\0\0\0\0\0\0\0\0");
        assert_eq!(mode[25..39], *b"TimeUS,Sel,Eff");
        assert!(mode[39..].iter().all(|&c| c == 0));
        let spn = &buf[24 * 89..25 * 89];
        assert_eq!(spn[3..9], [0x97, 39, b'S', b'P', b'N', 0]);
        assert_eq!(spn[9..25], *b"Qfffffff\0\0\0\0\0\0\0\0");
        assert_eq!(spn[25..53], *b"TimeUS,PN,PE,PD,VN,VE,VD,Hdg");
        assert!(spn[53..].iter().all(|&c| c == 0));
        let pidt = &buf[26 * 89..27 * 89];
        assert_eq!(pidt[3..9], [0x9A, 59, b'P', b'I', b'D', b'T']);
        assert_eq!(pidt[9..25], *b"Qffffffffffff   ");
        assert_eq!(pidt[25..73], *b"TimeUS,TarX,PX,IX,DX,TarY,PY,IY,DY,TarZ,PZ,IZ,DZ");
        assert!(pidt[73..].iter().all(|&c| c == 0));
        let ntch = &buf[27 * 89..28 * 89];
        assert_eq!(ntch[3..9], [0x9B, 40, b'N', b'T', b'C', b'H']);
        assert_eq!(ntch[9..25], *b"QfffffffB       ");
        assert_eq!(ntch[25..55], *b"TimeUS,GX,GY,GZ,F0,F1,F2,F3,On");
        assert!(ntch[55..].iter().all(|&c| c == 0));
        let exc = &buf[33 * 89..34 * 89];
        assert_eq!(exc[3..9], [0xA4, 17, b'E', b'X', b'C', 0]);
        assert_eq!(exc[9..25], *b"QBBf\0\0\0\0\0\0\0\0\0\0\0\0");
        assert_eq!(exc[25..42], *b"TimeUS,Ax,St,Val\0");
        assert!(exc[42..].iter().all(|&c| c == 0));
    }

    #[test]
    fn table_lengths() {
        let lens: Vec<(&str, u8)> = TYPES.iter().map(|d| (d.name, d.length)).collect();
        assert_eq!(
            lens,
            [
                ("FMT", 89),
                ("PARM", 35),
                ("MSG", 75),
                ("IMU", 43),
                ("BARO", 18),
                ("MAG", 18),
                ("GPS", 42),
                ("BAT", 20),
                ("RCIN", 39),
                ("DEV", 32),
                ("DSF", 33),
                ("NAV", 40),
                ("SETP", 44),
                ("DMD", 29),
                ("MOT", 29),
                ("ESC", 42),
                ("RCS", 28),
                ("FDS", 19),
                ("GPA", 24),
                ("GPV", 34),
                ("NKF1", 53),
                ("NKF2", 60),
                ("NKI", 22),
                ("MODE", 13),
                ("SPN", 39),
                ("PPS", 31),
                ("PIDT", 59),
                ("NTCH", 40),
                ("BFS", 18),
                ("RCL", 44),
                ("HREF", 31),
                ("HADP", 29),
                ("CLK", 65),
                ("EXC", 17)
            ]
        );
    }

    #[test]
    fn golden_exc() {
        let mut b = [0u8; 20];
        assert_eq!(encode_exc(&mut b, 0x0102_0304_0506_0708, 3, 11, -0.031), 17);
        let want = cat(&[
            &[0xA3, 0x95, 164],
            &[0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01],
            &[3, 11],
            &(-0.031f32).to_le_bytes(),
        ]);
        assert_eq!(b[..17], *want);
        assert_eq!(b[17..], [0; 3]);
        assert_eq!(encode_exc(&mut [0u8; 16], 1, 1, 1, 1.0), 0);
        assert!(!FLIGHT_TYPES.iter().any(|d| d.type_id == ID_EXC), "not part of the per-step block");
    }

    #[test]
    fn golden_href_and_hadp() {
        let mut b = [0u8; 40];
        let f = Href { ref_n: 9.8, source: 2, learn: 1, min_n: 4.5, max_n: 22.4, thr_max_g: 2.0, level: 642 };
        assert_eq!(encode_href(&mut b, 7, &f), 31);
        assert_eq!(b[..3], [0xA3, 0x95, 161]);
        assert_eq!(b[3..11], 7u64.to_le_bytes());
        assert_eq!(b[11..15], 9.8f32.to_le_bytes());
        assert_eq!(b[15..17], [2, 1]);
        assert_eq!(b[17..21], 4.5f32.to_le_bytes());
        assert_eq!(b[21..25], 22.4f32.to_le_bytes());
        assert_eq!(b[25..29], 2.0f32.to_le_bytes());
        assert_eq!(b[29..31], 642u16.to_le_bytes());
        assert_eq!(encode_href(&mut [0u8; 30], 7, &f), 0);
        let a = Hadp { old_n: 8.96, new_n: 9.73, new_level: 642, secs_s: 12.0, height_m: 4.0 };
        assert_eq!(encode_hadp(&mut b, 9, &a), 29);
        assert_eq!(b[..3], [0xA3, 0x95, 162]);
        assert_eq!(b[11..15], 8.96f32.to_le_bytes());
        assert_eq!(b[15..19], 9.73f32.to_le_bytes());
        assert_eq!(b[19..21], 642u16.to_le_bytes());
        assert_eq!(b[25..29], 4.0f32.to_le_bytes());
        assert_eq!(encode_hadp(&mut [0u8; 28], 9, &a), 0);
        assert!(!FLIGHT_TYPES.iter().any(|d| d.type_id == ID_HREF || d.type_id == ID_HADP), "not part of the per-step block");
    }

    #[test]
    fn golden_parm() {
        let mut b = [0u8; 35];
        assert_eq!(encode_parm(&mut b, 1, b"A", 1.0, 2.0), 35);
        let want = cat(&[
            &[0xA3, 0x95, 0x81],
            &[1, 0, 0, 0, 0, 0, 0, 0],
            &[0x41],
            &[0; 15],
            &[0x00, 0x00, 0x80, 0x3F],
            &[0x00, 0x00, 0x00, 0x40],
        ]);
        assert_eq!(b.as_slice(), want);
    }

    #[test]
    fn golden_msg_and_text_rules() {
        let mut b = [0u8; 75];
        assert_eq!(encode_msg(&mut b, 2, b"Hi"), 75);
        assert_eq!(
            b.as_slice(),
            cat(&[
                &[0xA3, 0x95, 0x82, 2, 0, 0, 0, 0, 0, 0, 0, 0x48, 0x69],
                &[0; 62]
            ])
        );
        assert_eq!(encode_msg(&mut b, 2, &[b'x'; 70]), 75);
        assert_eq!(b[11..], [b'x'; 64]);
        assert_eq!(encode_msg(&mut b, 2, b"a\0b"), 75);
        assert_eq!(b[11..14], [b'a', 0, 0]);
        let mut p = [0u8; 35];
        encode_parm(&mut p, 0, &[b'N'; 20], 0.0, 0.0);
        assert_eq!(p[11..27], [b'N'; 16]);
        assert_eq!(p[27..31], [0; 4]);
    }

    #[test]
    fn golden_imu() {
        let mut b = [0u8; 43];
        assert_eq!(
            encode_imu(&mut b, 3, 1, [1.0, 2.0, -1.0], [0.5, 3.0, 4.0], 2.0, 1, -20),
            43
        );
        let want = cat(&[
            &[0xA3, 0x95, 0x83, 3, 0, 0, 0, 0, 0, 0, 0, 1],
            &[0, 0, 0x80, 0x3F, 0, 0, 0, 0x40, 0, 0, 0x80, 0xBF],
            &[0, 0, 0, 0x3F, 0, 0, 0x40, 0x40, 0, 0, 0x80, 0x40],
            &[0, 0, 0, 0x40],
            &[1, 0xEC, 0xFF],
        ]);
        assert_eq!(b.as_slice(), want);
        encode_imu(&mut b, 3, 1, [0.0; 3], [0.0; 3], 0.0, 2, -40_000);
        assert_eq!(b[40..], [2, 0x00, 0x80]);
        encode_imu(&mut b, 3, 1, [0.0; 3], [0.0; 3], 0.0, 0, i32::MAX);
        assert_eq!(b[40..], [0, 0xFF, 0x7F]);
    }

    #[test]
    fn golden_baro() {
        let mut b = [0u8; 18];
        assert_eq!(encode_baro(&mut b, 4, 0, 100_000.0, 25.5), 18);
        assert_eq!(
            b,
            [
                0xA3, 0x95, 0x84, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x50, 0xC3, 0x47, 0xF6, 0x09
            ]
        );
        encode_baro(&mut b, 4, 0, 0.0, -0.005);
        assert_eq!(b[16..], [0xFF, 0xFF]);
        encode_baro(&mut b, 4, 0, 0.0, 1000.0);
        assert_eq!(b[16..], [0xFF, 0x7F]);
    }

    #[test]
    fn golden_mag() {
        let mut b = [0u8; 18];
        assert_eq!(encode_mag(&mut b, 5, 1, [1000, -1, -1000]), 18);
        assert_eq!(
            b,
            [
                0xA3, 0x95, 0x85, 5, 0, 0, 0, 0, 0, 0, 0, 1, 0xE8, 0x03, 0xFF, 0xFF, 0x18, 0xFC
            ]
        );
    }

    #[test]
    fn golden_gps() {
        let g = Gps {
            inst: 0,
            status: 3,
            gms: 18_000,
            gwk: 2445,
            nsats: 12,
            hdop_x100: 95,
            lat_e7: 0x0102_0304,
            lng_e7: -1,
            alt_cm: 123_456,
            speed_mps: 1.0,
            course_deg: 2.0,
        };
        let mut b = [0u8; 42];
        assert_eq!(encode_gps(&mut b, 6, &g), 42);
        let want = cat(&[
            &[0xA3, 0x95, 0x86, 6, 0, 0, 0, 0, 0, 0, 0, 0, 3],
            &[0x50, 0x46, 0, 0, 0x8D, 0x09, 12, 0x5F, 0],
            &[4, 3, 2, 1, 0xFF, 0xFF, 0xFF, 0xFF, 0x40, 0xE2, 1, 0],
            &[0, 0, 0x80, 0x3F, 0, 0, 0, 0x40],
        ]);
        assert_eq!(b.as_slice(), want);
        let mut g2 = g;
        g2.hdop_x100 = 60_000;
        encode_gps(&mut b, 6, &g2);
        assert_eq!(b[20..22], [0xFF, 0x7F]);
    }

    #[test]
    fn golden_bat() {
        let mut b = [0u8; 20];
        assert_eq!(encode_bat(&mut b, 7, 0, 3.0, 0.5), 20);
        assert_eq!(
            b,
            [
                0xA3, 0x95, 0x87, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x40, 0x40, 0, 0, 0, 0x3F
            ]
        );
    }

    #[test]
    fn golden_rcin() {
        let mut ch = [0u16; 14];
        ch[0] = 1500;
        ch[1] = 1000;
        let mut b = [0u8; 39];
        assert_eq!(encode_rcin(&mut b, 8, &ch), 39);
        let want = cat(&[
            &[
                0xA3, 0x95, 0x88, 8, 0, 0, 0, 0, 0, 0, 0, 0xDC, 0x05, 0xE8, 0x03,
            ],
            &[0; 24],
        ]);
        assert_eq!(b.as_slice(), want);
    }

    #[test]
    fn golden_dev() {
        let d = Dev {
            id: 7,
            state: 2,
            err: 1,
            samples: 0x0102_0304,
            errors: 5,
            timeouts: 6,
            recoveries: 7,
            attempts: 8,
            overflows: 9,
        };
        let mut b = [0u8; 32];
        assert_eq!(encode_dev(&mut b, 9, &d), 32);
        assert_eq!(
            b,
            [
                0xA3, 0x95, 0x89, 9, 0, 0, 0, 0, 0, 0, 0, 7, 2, 1, 4, 3, 2, 1, 5, 0, 0, 0, 6, 0, 0,
                0, 7, 0, 8, 0, 9, 0
            ]
        );
    }

    #[test]
    fn golden_dsf() {
        let d = Dsf {
            dropped: 1,
            blocks: 0x1_0001,
            bytes: 3,
            free_min: 4,
            free_max: 5,
            free_avg: 6,
        };
        let mut b = [0u8; 33];
        assert_eq!(encode_dsf(&mut b, 10, &d), 33);
        assert_eq!(
            b,
            [
                0xA3, 0x95, 0x8A, 10, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 3, 0, 0, 0, 4, 0, 0,
                0, 5, 0, 0, 0, 6, 0, 0, 0
            ]
        );
    }

    #[test]
    fn golden_gpa() {
        let mut b = [0u8; 24];
        assert_eq!(
            encode_gpa(&mut b, 7, 150, Some(3000), Some(4000), Some(2500), 200),
            24
        );
        assert_eq!(
            b,
            [
                0xA3, 0x95, 0x92, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0x96, 0x00, 0x00, 0x00, 0xA0, 0x40,
                0x00, 0x00, 0x20, 0x40, 0xC8, 0x00
            ]
        );
        assert_eq!(GPA.format, "QBcffH");
        assert_eq!(GPA.columns, "TimeUS,I,VDop,HAcc,VAcc,Delta");
        assert_eq!(ID_GPA, 146);
    }

    #[test]
    fn golden_gpv() {
        let mut b = [0xEEu8; 40];
        assert_eq!(encode_gpv(&mut b, 7, [-12, 34, -1], 542_618_800, 450, 25_118), 34);
        let want = cat(&[
            &[0xA3, 0x95, 0x98],
            &7u64.to_le_bytes(),
            &[0],
            &(-12i32).to_le_bytes(),
            &34i32.to_le_bytes(),
            &(-1i32).to_le_bytes(),
            &542_618_800u32.to_le_bytes(),
            &450u32.to_le_bytes(),
            &25_118u16.to_le_bytes(),
        ]);
        assert_eq!(b[..34], want[..]);
        assert_eq!(b[34..], [0xEE; 6], "nothing beyond the record is touched");
        assert_eq!(b[12..16], [0xF4, 0xFF, 0xFF, 0xFF]);
        assert_eq!(GPV.format, "QBiiiIIH");
        assert_eq!(GPV.columns, "TimeUS,I,VelN,VelE,VelD,GMS,Spd,Hdg");
        assert_eq!(ID_GPV, 152);
        assert_eq!(encode_gpv(&mut [0u8; 33], 7, [0; 3], 0, 0, 0), 0);
    }

    #[test]
    fn golden_nkf1() {
        let mut b = [0xEEu8; 60];
        let n = encode_nkf1(&mut b, 7, 1, [1.0, 0.0, 0.0, -0.5], [0.25, -2.0, 0.0], [3.0, -4.0, 1.5], 0x55);
        assert_eq!(n, 53);
        let floats: [f32; 10] = [1.0, 0.0, 0.0, -0.5, 0.25, -2.0, 0.0, 3.0, -4.0, 1.5];
        let mut want = cat(&[&[0xA3, 0x95, 0x93], &7u64.to_le_bytes(), &[1]]);
        for f in floats {
            want.extend_from_slice(&f.to_le_bytes());
        }
        want.push(0x55);
        assert_eq!(b[..53], want[..]);
        assert_eq!(b[53..], [0xEE; 7], "nothing beyond the record is touched");
        assert_eq!(b[24..28], [0x00, 0x00, 0x00, 0xBF]);
        assert_eq!(NKF1.format, "QBffffffffffB");
        assert_eq!(NKF1.columns, "TimeUS,I,Q1,Q2,Q3,Q4,VN,VE,VD,PN,PE,PD,Vld");
        assert_eq!(ID_NKF1, 147);
        assert_eq!(encode_nkf1(&mut [0u8; 52], 7, 1, [0.0; 4], [0.0; 3], [0.0; 3], 0), 0);
    }

    #[test]
    fn golden_nkf2() {
        let mut b = [0xEEu8; 64];
        let inf = f32::INFINITY;
        let n = encode_nkf2(&mut b, 7, 0, [0.0; 3], [0.0, 0.0, 0.125], [inf, inf], [inf, 0.5], [inf, 2.0]);
        assert_eq!(n, 60);
        let floats: [f32; 12] = [0.0, 0.0, 0.0, 0.0, 0.0, 0.125, inf, inf, inf, 0.5, inf, 2.0];
        let mut want = cat(&[&[0xA3, 0x95, 0x94], &7u64.to_le_bytes(), &[0]]);
        for f in floats {
            want.extend_from_slice(&f.to_le_bytes());
        }
        assert_eq!(b[..60], want[..]);
        assert_eq!(b[60..], [0xEE; 4], "nothing beyond the record is touched");
        assert_eq!(b[36..40], [0x00, 0x00, 0x80, 0x7F]);
        assert_eq!(NKF2.format, "QBffffffffffff");
        assert_eq!(NKF2.columns, "TimeUS,I,GBX,GBY,GBZ,ABX,ABY,ABZ,STlt,SHdg,SVne,SVd,SPne,SPd");
        assert_eq!(ID_NKF2, 148);
        assert_eq!(encode_nkf2(&mut [0u8; 59], 7, 0, [0.0; 3], [0.0; 3], [0.0; 2], [0.0; 2], [0.0; 2]), 0);
    }

    #[test]
    fn golden_mode_and_spn() {
        let mut b = [0u8; 13];
        assert_eq!(encode_mode(&mut b, 7, 2, 1), 13);
        assert_eq!(b, [0xA3, 0x95, 0x96, 7, 0, 0, 0, 0, 0, 0, 0, 2, 1]);
        assert_eq!(encode_mode(&mut [0u8; 12], 7, 2, 1), 0);
        let mut b = [0u8; 39];
        assert_eq!(
            encode_spn(&mut b, 7, [1.0, 2.0, -1.5], [0.0, 0.0, 0.5], -2.0),
            39
        );
        let want = cat(&[
            &[0xA3, 0x95, 0x97],
            &[7, 0, 0, 0, 0, 0, 0, 0],
            &[0x00, 0x00, 0x80, 0x3F],
            &[0x00, 0x00, 0x00, 0x40],
            &[0x00, 0x00, 0xC0, 0xBF],
            &[0x00, 0x00, 0x00, 0x00],
            &[0x00, 0x00, 0x00, 0x00],
            &[0x00, 0x00, 0x00, 0x3F],
            &[0x00, 0x00, 0x00, 0xC0],
        ]);
        assert_eq!(b.as_slice(), want);
        assert_eq!(encode_spn(&mut [0u8; 38], 7, [0.0; 3], [0.0; 3], 0.0), 0);
        assert_eq!((ID_MODE, ID_SPN), (150, 151));
        assert_eq!((MODE.format, MODE.columns), ("QBB", "TimeUS,Sel,Eff"));
        assert_eq!(
            (SPN.format, SPN.columns),
            ("Qfffffff", "TimeUS,PN,PE,PD,VN,VE,VD,Hdg")
        );
    }

    #[test]
    fn golden_pidt_and_ntch() {
        let mut b = [0xEEu8; 70];
        assert_eq!(
            encode_pidt(
                &mut b,
                7,
                [1.0, 5.0, 9.0],
                [2.0, 6.0, 10.0],
                [3.0, 7.0, 11.0],
                [4.0, 8.0, 12.0]
            ),
            59
        );
        let mut want = cat(&[&[0xA3, 0x95, 0x9A], &7u64.to_le_bytes()]);
        for v in 1..=12 {
            want.extend_from_slice(&(v as f32).to_le_bytes());
        }
        assert_eq!(b[..59], want[..]);
        assert_eq!(b[59..], [0xEE; 11], "nothing beyond the record is touched");
        assert_eq!(encode_pidt(&mut [0u8; 58], 7, [0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]), 0);
        let mut b = [0xEEu8; 50];
        assert_eq!(encode_ntch(&mut b, 7, [1.0, 2.0, 3.0], [4.0, 5.0, 6.0, 7.0], true), 40);
        let mut want = cat(&[&[0xA3, 0x95, 0x9B], &7u64.to_le_bytes()]);
        for v in 1..=7 {
            want.extend_from_slice(&(v as f32).to_le_bytes());
        }
        want.push(1);
        assert_eq!(b[..40], want[..]);
        assert_eq!(b[40..], [0xEE; 10], "nothing beyond the record is touched");
        assert_eq!(encode_ntch(&mut [0u8; 39], 7, [0.0; 3], [0.0; 4], false), 0);
        assert_eq!((ID_PIDT, ID_NTCH), (154, 155));
        assert_eq!(PIDT.format, "Qffffffffffff");
        assert_eq!(NTCH.format, "QfffffffB");
    }

    #[test]
    fn golden_bfs() {
        let mut b = [0xEEu8; 20];
        assert_eq!(encode_bfs(&mut b, 7, 2, 1, 13.5, 4), 18);
        let want = cat(&[&[0xA3, 0x95, 0x9D], &7u64.to_le_bytes(), &[2, 1], &13.5f32.to_le_bytes(), &[4]]);
        assert_eq!(b[..18], want[..]);
        assert_eq!(b[18..], [0xEE; 2], "nothing beyond the record is touched");
        assert_eq!(encode_bfs(&mut [0u8; 17], 7, 2, 1, 13.5, 4), 0);
        assert_eq!((ID_BFS, BFS.format, BFS.length), (157, "QBBfB", 18));
        assert!(!FLIGHT_TYPES.iter().any(|d| d.type_id == ID_BFS), "not part of the per-step block");
    }

    #[test]
    fn golden_rcl() {
        let d = Rcl {
            mode: 2,
            sticks: 3,
            link_reports: 4,
            radio_reports: 5,
            rx_bytes: 6,
            crc_errors: 7,
            garbage_bytes: 8,
            uart_errors: 9,
            heartbeat_age_ms: u32::MAX,
        };
        let mut b = [0xEEu8; 46];
        assert_eq!(encode_rcl(&mut b, 10, &d), 44);
        let want = cat(&[
            &[0xA3, 0x95, 0x9E],
            &10u64.to_le_bytes(),
            &[2],
            &3u32.to_le_bytes(),
            &4u32.to_le_bytes(),
            &5u32.to_le_bytes(),
            &6u32.to_le_bytes(),
            &7u32.to_le_bytes(),
            &8u32.to_le_bytes(),
            &9u32.to_le_bytes(),
            &u32::MAX.to_le_bytes(),
        ]);
        assert_eq!(b[..44], want[..]);
        assert_eq!(b[44..], [0xEE; 2]);
        assert_eq!(encode_rcl(&mut [0u8; 43], 10, &d), 0);
        assert_eq!((ID_RCL, RCL.format, RCL.length), (158, "QBIIIIIIII", 44));
    }

    #[test]
    fn golden_nki() {
        let mut b = [0xEEu8; 30];
        assert_eq!(encode_nki(&mut b, 7, 1, 6, -1.0, 0.25, 1), 22);
        let want = cat(&[
            &[0xA3, 0x95, 0x95],
            &7u64.to_le_bytes(),
            &[1, 6],
            &[0x00, 0x00, 0x80, 0xBF],
            &[0x00, 0x00, 0x80, 0x3E],
            &[1],
        ]);
        assert_eq!(b[..22], want[..]);
        assert_eq!(b[22..], [0xEE; 8], "nothing beyond the record is touched");
        assert_eq!(NKI.format, "QBBffB");
        assert_eq!(NKI.columns, "TimeUS,I,Src,Inn,Var,Ok");
        assert_eq!(ID_NKI, 149);
        assert_eq!(encode_nki(&mut [0u8; 21], 7, 1, 6, -1.0, 0.25, 1), 0);
    }

    #[test]
    fn gpa_unknown_values_and_saturation() {
        let f = |b: &[u8], at: usize| f32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        let mut b = [0u8; 24];
        assert_eq!(encode_gpa(&mut b, 1, u16::MAX, None, None, None, 0), 24);
        assert_eq!(b[12..14], 32_767i16.to_le_bytes());
        assert!(f(&b, 14).is_nan() && f(&b, 18).is_nan());
        encode_gpa(&mut b, 1, 0, Some(3000), None, Some(1500), 0);
        assert!(f(&b, 14).is_nan());
        assert_eq!(f(&b, 18), 1.5);
        encode_gpa(&mut b, 1, 0, None, Some(3000), None, 0);
        assert!(f(&b, 14).is_nan() && f(&b, 18).is_nan());
        encode_gpa(&mut b, 1, 0, Some(3000), Some(4000), None, 0);
        assert!((f(&b, 14) - 5.0).abs() < 1e-6);
        encode_gpa(&mut b, 1, 0, None, None, None, 65_535);
        assert_eq!(b[22..24], [0xFF, 0xFF]);
        encode_gpa(&mut b, 1, 0, None, None, None, 70_000);
        assert_eq!(b[22..24], [0xFF, 0xFF]);
        assert_eq!(encode_gpa(&mut [0x55u8; 23], 1, 0, None, None, None, 0), 0);
    }

    #[test]
    fn gpa_delta_is_ms_since_the_previous_sample_and_0_for_the_first() {
        assert_eq!(gpa_delta_ms(None, 5_000_000), 0);
        assert_eq!(gpa_delta_ms(Some(5_000_000), 5_200_000), 200);
        assert_eq!(gpa_delta_ms(Some(5_000_000), 5_100_999), 100);
        assert_eq!(gpa_delta_ms(Some(5_000_000), 6_000_000), 1000);
        assert_eq!(gpa_delta_ms(Some(5_000_000), 4_000_000), 0);
        assert_eq!(gpa_delta_ms(Some(0), u64::MAX), u32::MAX);
        let mut b = [0u8; 24];
        encode_gpa(
            &mut b,
            1,
            0,
            None,
            None,
            None,
            gpa_delta_ms(Some(0), 70_000_000),
        );
        assert_eq!(b[22..24], [0xFF, 0xFF]);
    }

    #[test]
    fn new_encoders_write_their_table_length_and_nothing_into_a_short_buffer() {
        let mut b = [0u8; 64];
        assert_eq!(encode_esc(&mut b, 1, [1; 4], [2; 4], [3; 4], 5, 0x1234), 42);
        assert_eq!(b[39..42], [5, 0x34, 0x12]);
        assert_eq!(encode_rcs(&mut b, 1, [1.0; 4], true), 28);
        assert_eq!(encode_fds(&mut b, 1, 1, 2), 19);
        let mut e = [0x55u8; 41];
        assert_eq!(encode_esc(&mut e, 1, [1; 4], [2; 4], [3; 4], 5, 6), 0);
        assert_eq!(e, [0x55; 41]);
        let mut r = [0x55u8; 27];
        assert_eq!(encode_rcs(&mut r, 1, [1.0; 4], true), 0);
        assert_eq!(r, [0x55; 27]);
        let mut f = [0x55u8; 18];
        assert_eq!(encode_fds(&mut f, 1, 1, 2), 0);
        assert_eq!(f, [0x55; 18]);
        assert_eq!(encode_esc(&mut [], 1, [0; 4], [0; 4], [0; 4], 0, 0), 0);
    }

    #[test]
    fn a_short_buffer_is_left_untouched_by_the_header_and_the_fmt_record() {
        let mut header = [0x55u8; HEADER_SEQUENCE_LEN - 1];
        assert_eq!(write_header(&mut header), 0);
        assert!(header.iter().all(|&c| c == 0x55));
        let mut fmt = [0x55u8; 88];
        assert_eq!(fmt_record(&FMT, &mut fmt), 0);
        assert!(fmt.iter().all(|&c| c == 0x55));
    }

    #[test]
    fn baro_temperature_nan_is_zero_and_saturates_negative() {
        let mut b = [0u8; 18];
        encode_baro(&mut b, 4, 0, 0.0, f32::NAN);
        assert_eq!(b[16..], [0x00, 0x00]);
        encode_baro(&mut b, 4, 0, 0.0, -1000.0);
        assert_eq!(b[16..], [0x00, 0x80]);
    }

    #[test]
    fn too_small_buffer_writes_nothing() {
        let mut b = [0x55u8; 17];
        assert_eq!(encode_baro(&mut b, 1, 0, 1.0, 1.0), 0);
        assert_eq!(b, [0x55; 17]);
        assert_eq!(encode_rcin(&mut [0u8; 38], 1, &[0; 14]), 0);
        assert_eq!(encode_dsf(&mut [], 1, &Dsf::default()), 0);
    }

    #[test]
    fn gps_week_known_dates() {
        assert_eq!(gps_week_ms(1980, 1, 6, 0, 0, 0, 0), (0, 18_000));
        assert_eq!(gps_week_ms(2026, 11, 15, 0, 0, 0, 0), (2445, 18_000));
        assert_eq!(
            gps_week_ms(2026, 11, 15, 12, 34, 56, 789),
            (2445, 45_314_789)
        );
        assert_eq!(gps_week_ms(2026, 11, 14, 23, 59, 42, 0), (2445, 0));
        assert_eq!(
            gps_week_ms(2026, 11, 14, 23, 59, 41, 999),
            (2444, 604_799_999)
        );
        let (w1, m1) = gps_week_ms(2024, 2, 29, 0, 0, 0, 0);
        let (w2, m2) = gps_week_ms(2024, 3, 1, 0, 0, 0, 0);
        assert_eq!(
            (i64::from(w2) - i64::from(w1)) * 604_800_000 + i64::from(m2) - i64::from(m1),
            86_400_000
        );
    }

    #[test]
    fn gps_week_no_time() {
        assert_eq!(gps_week_ms(1980, 1, 5, 23, 59, 59, 999), (0, 0));
        assert_eq!(gps_week_ms(2026, 0, 15, 0, 0, 0, 0), (0, 0));
        assert_eq!(gps_week_ms(2026, 13, 15, 0, 0, 0, 0), (0, 0));
        assert_eq!(gps_week_ms(2026, 11, 0, 0, 0, 0, 0), (0, 0));
        assert_eq!(gps_week_ms(2026, 11, 15, 24, 0, 0, 0), (0, 0));
        assert_eq!(gps_week_ms(2026, 11, 15, 0, 60, 0, 0), (0, 0));
        assert_eq!(gps_week_ms(2026, 11, 15, 0, 0, 0, 1000), (0, 0));
        assert_eq!(gps_week_ms(9999, 12, 31, 0, 0, 0, 0), (0, 0));
    }
}
