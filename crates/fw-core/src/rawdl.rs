pub const REQUEST_MAGIC: [u8; 4] = *b"MRVQ";
pub const REPLY_MAGIC: [u8; 4] = *b"MRVR";
pub const REQUEST_LEN: usize = 19;
pub const HEADER_LEN: usize = 16;
pub const CRC_LEN: usize = 4;
pub const LIST_ENTRY_LEN: usize = 6;
pub const BLOCK: usize = 512;

pub const OP_LIST: u8 = 1;
pub const OP_READ: u8 = 2;
pub const OP_EXIT: u8 = 3;

pub const STATUS_OK: u8 = 0;
pub const STATUS_BAD_CRC: u8 = 1;
pub const STATUS_BAD_REQUEST: u8 = 2;
pub const STATUS_NO_LOG: u8 = 3;
pub const STATUS_IO: u8 = 4;
pub const STATUS_BUSY: u8 = 5;

const NIBBLE: [u32; 16] = [
    0x0000_0000, 0x1DB7_1064, 0x3B6E_20C8, 0x26D9_30AC,
    0x76DC_4190, 0x6B6B_51F4, 0x4DB2_6158, 0x5005_713C,
    0xEDB8_8320, 0xF00F_9344, 0xD6D6_A3E8, 0xCB61_B38C,
    0x9B64_C2B0, 0x86D3_D2D4, 0xA00A_E278, 0xBDBD_F21C,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Crc32(u32);

impl Crc32 {
    pub const fn new() -> Self {
        Self(u32::MAX)
    }

    pub fn update(&mut self, data: &[u8]) {
        let mut c = self.0;
        for &b in data {
            c ^= u32::from(b);
            c = (c >> 4) ^ NIBBLE.get((c & 15) as usize).copied().unwrap_or(0);
            c = (c >> 4) ^ NIBBLE.get((c & 15) as usize).copied().unwrap_or(0);
        }
        self.0 = c;
    }

    pub fn finish(&self) -> u32 {
        !self.0
    }
}

impl Default for Crc32 {
    fn default() -> Self {
        Self::new()
    }
}

pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = Crc32::new();
    crc.update(data);
    crc.finish()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    List,
    Read,
    Exit,
}

impl Op {
    pub fn byte(self) -> u8 {
        match self {
            Self::List => OP_LIST,
            Self::Read => OP_READ,
            Self::Exit => OP_EXIT,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    pub op: Op,
    pub id: u16,
    pub offset: u32,
    pub length: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Refused {
    pub op: u8,
    pub status: u8,
    pub id: u16,
    pub offset: u32,
    pub length: u32,
}

fn le16(b: &[u8], at: usize) -> u16 {
    b.get(at..at + 2)
        .and_then(|s| s.try_into().ok())
        .map_or(0, u16::from_le_bytes)
}

fn le32(b: &[u8], at: usize) -> u32 {
    b.get(at..at + 4)
        .and_then(|s| s.try_into().ok())
        .map_or(0, u32::from_le_bytes)
}

pub fn parse(frame: &[u8; REQUEST_LEN]) -> Result<Request, Refused> {
    let op = frame.get(4).copied().unwrap_or(0);
    let id = le16(frame, 5);
    let offset = le32(frame, 7);
    let length = le32(frame, 11);
    let refused = |status| Refused {
        op,
        status,
        id,
        offset,
        length,
    };
    if frame.get(..4) != Some(&REQUEST_MAGIC[..]) {
        return Err(refused(STATUS_BAD_REQUEST));
    }
    if crc32(frame.get(..REQUEST_LEN - CRC_LEN).unwrap_or(&[])) != le32(frame, REQUEST_LEN - CRC_LEN) {
        return Err(refused(STATUS_BAD_CRC));
    }
    let op = match op {
        OP_LIST => Op::List,
        OP_READ if length > 0 => Op::Read,
        OP_EXIT => Op::Exit,
        _ => return Err(refused(STATUS_BAD_REQUEST)),
    };
    Ok(Request {
        op,
        id,
        offset,
        length,
    })
}

pub fn request(op: u8, id: u16, offset: u32, length: u32) -> [u8; REQUEST_LEN] {
    let mut frame = [0u8; REQUEST_LEN];
    let body = REQUEST_MAGIC
        .iter()
        .copied()
        .chain([op])
        .chain(id.to_le_bytes())
        .chain(offset.to_le_bytes())
        .chain(length.to_le_bytes());
    for (dst, src) in frame.iter_mut().zip(body) {
        *dst = src;
    }
    let crc = crc32(frame.get(..REQUEST_LEN - CRC_LEN).unwrap_or(&[]));
    if let Some(dst) = frame.get_mut(REQUEST_LEN - CRC_LEN..) {
        dst.copy_from_slice(&crc.to_le_bytes());
    }
    frame
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Deframer {
    buf: [u8; REQUEST_LEN],
    len: usize,
}

impl Deframer {
    pub const fn new() -> Self {
        Self {
            buf: [0; REQUEST_LEN],
            len: 0,
        }
    }

    pub fn push(&mut self, byte: u8) -> Option<Result<Request, Refused>> {
        if let Some(&want) = REQUEST_MAGIC.get(self.len)
            && byte != want
        {
            self.len = 0;
            if Some(&byte) != REQUEST_MAGIC.first() {
                return None;
            }
        }
        if let Some(slot) = self.buf.get_mut(self.len) {
            *slot = byte;
        }
        self.len += 1;
        if self.len < REQUEST_LEN {
            return None;
        }
        self.len = 0;
        Some(parse(&self.buf))
    }
}

impl Default for Deframer {
    fn default() -> Self {
        Self::new()
    }
}

pub fn header(op: u8, status: u8, id: u16, offset: u32, length: u32) -> [u8; HEADER_LEN] {
    let mut h = [0u8; HEADER_LEN];
    let body = REPLY_MAGIC
        .iter()
        .copied()
        .chain([op, status])
        .chain(id.to_le_bytes())
        .chain(offset.to_le_bytes())
        .chain(length.to_le_bytes());
    for (dst, src) in h.iter_mut().zip(body) {
        *dst = src;
    }
    h
}

pub fn header_length(h: &[u8]) -> usize {
    le32(h, 12) as usize
}

pub fn empty_reply(op: u8, status: u8, id: u16, offset: u32) -> [u8; HEADER_LEN + CRC_LEN] {
    let mut frame = [0u8; HEADER_LEN + CRC_LEN];
    let h = header(op, status, id, offset, 0);
    if let Some(dst) = frame.get_mut(..HEADER_LEN) {
        dst.copy_from_slice(&h);
    }
    if let Some(dst) = frame.get_mut(HEADER_LEN..) {
        dst.copy_from_slice(&crc32(&h).to_le_bytes());
    }
    frame
}

pub fn refusal(r: &Refused) -> [u8; HEADER_LEN + CRC_LEN] {
    empty_reply(r.op, r.status, r.id, r.offset)
}

pub fn list_entry(id: u16, size: u32) -> [u8; LIST_ENTRY_LEN] {
    let mut e = [0u8; LIST_ENTRY_LEN];
    for (dst, src) in e.iter_mut().zip(id.to_le_bytes().into_iter().chain(size.to_le_bytes())) {
        *dst = src;
    }
    e
}

pub fn read_len(pos: u64, end: u64, max: usize) -> usize {
    let left = usize::try_from(end.saturating_sub(pos)).unwrap_or(usize::MAX);
    let into_block = (pos % BLOCK as u64) as usize;
    if into_block != 0 {
        return left.min(BLOCK - into_block);
    }
    left.min(max / BLOCK * BLOCK)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    #[test]
    fn crc32_is_the_ieee_crc_of_zlib() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32(b""), 0);
        assert_eq!(crc32(b"The quick brown fox jumps over the lazy dog"), 0x414F_A339);
        let mut split = Crc32::new();
        split.update(b"1234");
        split.update(b"56789");
        assert_eq!(split.finish(), 0xCBF4_3926);
    }

    #[test]
    fn a_request_built_by_request_parses_back() {
        let frame = request(OP_READ, 7, 4096, 4 << 20);
        assert_eq!(&frame[..4], b"MRVQ");
        assert_eq!(
            frame[..15],
            [b'M', b'R', b'V', b'Q', 2, 7, 0, 0, 16, 0, 0, 0, 0, 64, 0]
        );
        assert_eq!(
            parse(&frame),
            Ok(Request {
                op: Op::Read,
                id: 7,
                offset: 4096,
                length: 4 << 20
            })
        );
        assert_eq!(parse(&request(OP_LIST, 0, 0, 0)).map(|r| r.op), Ok(Op::List));
        assert_eq!(parse(&request(OP_EXIT, 0, 0, 0)).map(|r| r.op), Ok(Op::Exit));
    }

    #[test]
    fn a_bad_crc_an_unknown_op_and_an_empty_read_are_refused_with_the_fields_echoed() {
        let mut frame = request(OP_READ, 3, 512, 100);
        frame[18] ^= 1;
        assert_eq!(
            parse(&frame),
            Err(Refused {
                op: OP_READ,
                status: STATUS_BAD_CRC,
                id: 3,
                offset: 512,
                length: 100
            })
        );
        assert_eq!(parse(&request(9, 1, 2, 3)).map_err(|r| (r.op, r.status)), Err((9, STATUS_BAD_REQUEST)));
        assert_eq!(parse(&request(0, 1, 2, 3)).map_err(|r| r.status), Err(STATUS_BAD_REQUEST));
        assert_eq!(parse(&request(OP_READ, 1, 0, 0)).map_err(|r| r.status), Err(STATUS_BAD_REQUEST));
    }

    #[test]
    fn the_deframer_finds_requests_after_noise_and_across_pieces() {
        let a = request(OP_LIST, 0, 0, 0);
        let b = request(OP_READ, 2, 0, 1000);
        let mut stream: Vec<u8> = b"\xfd\x09MRV MR".to_vec();
        stream.extend_from_slice(&a);
        stream.extend_from_slice(b"xx");
        stream.extend_from_slice(&b);
        let mut d = Deframer::new();
        let got: Vec<_> = stream.iter().filter_map(|&x| d.push(x)).collect();
        assert_eq!(got.len(), 2, "{got:?}");
        assert_eq!(got[0].map(|r| r.op), Ok(Op::List));
        assert_eq!(got[1].map(|r| (r.op, r.id, r.length)), Ok((Op::Read, 2, 1000)));
        let mut d = Deframer::new();
        assert!(b[..10].iter().all(|&x| d.push(x).is_none()));
        let rest: Vec<_> = b[10..].iter().filter_map(|&x| d.push(x)).collect();
        assert_eq!(rest.len(), 1);
    }

    #[test]
    fn a_corrupt_request_costs_its_own_frame_only() {
        let mut bad = request(OP_READ, 1, 0, 10);
        bad[10] ^= 0xff;
        let good = request(OP_EXIT, 0, 0, 0);
        let mut d = Deframer::new();
        let got: Vec<_> = bad.iter().chain(good.iter()).filter_map(|&x| d.push(x)).collect();
        assert_eq!(got.len(), 2);
        assert_eq!(got[0].map_err(|r| r.status), Err(STATUS_BAD_CRC));
        assert_eq!(got[1].map(|r| r.op), Ok(Op::Exit));
    }

    #[test]
    fn a_reply_header_is_little_endian_with_its_crc_over_header_and_payload() {
        let h = header(OP_READ, STATUS_OK, 0x0102, 0x0A0B_0C0D, 7680);
        assert_eq!(
            h,
            [b'M', b'R', b'V', b'R', 2, 0, 2, 1, 0x0D, 0x0C, 0x0B, 0x0A, 0x00, 0x1E, 0, 0]
        );
        assert_eq!(header_length(&h), 7680);
        let e = empty_reply(OP_EXIT, STATUS_OK, 0, 0);
        assert_eq!(header_length(&e), 0);
        assert_eq!(e[16..], crc32(&e[..16]).to_le_bytes());
        let r = refusal(&Refused {
            op: 9,
            status: STATUS_BAD_REQUEST,
            id: 4,
            offset: 8,
            length: 99,
        });
        assert_eq!(&r[4..8], &[9, STATUS_BAD_REQUEST, 4, 0]);
        assert_eq!(header_length(&r), 0);
        assert_eq!(list_entry(0x0201, 0x0605_0403), [1, 2, 3, 4, 5, 6]);
    }

    #[test]
    fn read_len_aligns_to_blocks_then_reads_whole_blocks() {
        assert_eq!(read_len(0, 100_000, 7680), 7680);
        assert_eq!(read_len(0, 100_000, 8000), 7680);
        assert_eq!(read_len(100, 100_000, 7680), 412);
        assert_eq!(read_len(512, 1000, 7680), 488);
        assert_eq!(read_len(1000, 1000, 7680), 0);
        assert_eq!(read_len(2000, 1000, 7680), 0);
        assert_eq!(read_len(700, 710, 7680), 10);
    }
}
