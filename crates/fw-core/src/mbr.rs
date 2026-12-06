const ENTRY1: usize = 0x1be;
const TYPE: usize = 4;
const FIRST: usize = 8;
const COUNT: usize = 12;
const SIGNATURE: usize = 510;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Partition {
    pub kind: u8,
    pub first_block: u32,
    pub blocks: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WrongFormat {
    NoSignature,
    Type(u8),
    Empty,
    BeyondCard,
}

pub fn partition1(block0: &[u8; 512], capacity_blocks: u64) -> Result<Partition, WrongFormat> {
    let byte = |at: usize| block0.get(at).copied().unwrap_or(0);
    let word = |at: usize| u32::from_le_bytes([byte(at), byte(at + 1), byte(at + 2), byte(at + 3)]);
    if (byte(SIGNATURE), byte(SIGNATURE + 1)) != (0x55, 0xaa) {
        return Err(WrongFormat::NoSignature);
    }
    let kind = byte(ENTRY1 + TYPE);
    if kind != 0x0b && kind != 0x0c {
        return Err(WrongFormat::Type(kind));
    }
    let first_block = word(ENTRY1 + FIRST);
    let blocks = word(ENTRY1 + COUNT);
    if first_block == 0 || blocks == 0 {
        return Err(WrongFormat::Empty);
    }
    if u64::from(first_block) + u64::from(blocks) > capacity_blocks {
        return Err(WrongFormat::BeyondCard);
    }
    Ok(Partition {
        kind,
        first_block,
        blocks,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const CARD: u64 = 124_735_488;

    fn mbr(kind: u8, first: u32, blocks: u32) -> [u8; 512] {
        let mut b = [0u8; 512];
        b[ENTRY1 + 1..ENTRY1 + 4].copy_from_slice(&[0xfe, 0xff, 0xff]);
        b[ENTRY1 + TYPE] = kind;
        b[ENTRY1 + 5..ENTRY1 + 8].copy_from_slice(&[0xfe, 0xff, 0xff]);
        b[ENTRY1 + FIRST..ENTRY1 + FIRST + 4].copy_from_slice(&first.to_le_bytes());
        b[ENTRY1 + COUNT..ENTRY1 + COUNT + 4].copy_from_slice(&blocks.to_le_bytes());
        b[SIGNATURE] = 0x55;
        b[SIGNATURE + 1] = 0xaa;
        b
    }

    #[test]
    fn the_bench_cards_mbr_is_a_fat32_volume() {
        let blocks = (CARD - 2048) as u32;
        assert_eq!(
            partition1(&mbr(0x0c, 2048, blocks), CARD),
            Ok(Partition {
                kind: 0x0c,
                first_block: 2048,
                blocks
            })
        );
        assert_eq!(
            partition1(&mbr(0x0b, 63, 1_000), CARD).map(|p| p.kind),
            Ok(0x0b)
        );
    }

    #[test]
    fn partition_1_is_read_from_the_standard_mbr_byte_offsets_little_endian() {
        let mut b = [0u8; 512];
        b[450] = 0x0c;
        b[454..458].copy_from_slice(&[0x00, 0x08, 0x00, 0x00]);
        b[458..462].copy_from_slice(&[0xe8, 0x03, 0x00, 0x00]);
        b[510] = 0x55;
        b[511] = 0xaa;
        assert_eq!(
            partition1(&b, CARD),
            Ok(Partition {
                kind: 0x0c,
                first_block: 2048,
                blocks: 1_000
            })
        );
        b[510] = 0x00;
        assert_eq!(partition1(&b, CARD), Err(WrongFormat::NoSignature));
    }

    #[test]
    fn other_partition_types_are_the_wrong_format() {
        for kind in [0x00, 0x01, 0x04, 0x06, 0x07, 0x0e, 0x83, 0xee, 0xef] {
            assert_eq!(
                partition1(&mbr(kind, 2048, 1_000), CARD),
                Err(WrongFormat::Type(kind)),
                "{kind:#04x}"
            );
        }
    }

    #[test]
    fn no_signature_is_no_mbr() {
        let mut b = mbr(0x0c, 2048, 1_000);
        b[SIGNATURE + 1] = 0x00;
        assert_eq!(partition1(&b, CARD), Err(WrongFormat::NoSignature));
        assert_eq!(partition1(&[0; 512], CARD), Err(WrongFormat::NoSignature));
        assert_eq!(
            partition1(&[0xff; 512], CARD),
            Err(WrongFormat::NoSignature)
        );
    }

    #[test]
    fn a_fat_boot_sector_without_a_partition_table_is_the_wrong_format() {
        let mut b = [0u8; 512];
        b[..11].copy_from_slice(b"\xeb\x58\x90mkfs.fat");
        let message = b"This is not a bootable disk.  Please insert a bootable floppy";
        b[0x1a0..0x1a0 + message.len()].copy_from_slice(message);
        b[SIGNATURE] = 0x55;
        b[SIGNATURE + 1] = 0xaa;
        assert!(matches!(partition1(&b, CARD), Err(WrongFormat::Type(_))));
    }

    #[test]
    fn an_empty_or_oversized_partition_is_the_wrong_format() {
        assert_eq!(
            partition1(&mbr(0x0c, 0, 1_000), CARD),
            Err(WrongFormat::Empty)
        );
        assert_eq!(
            partition1(&mbr(0x0c, 2048, 0), CARD),
            Err(WrongFormat::Empty)
        );
        let fits = (CARD - 2048) as u32;
        assert_eq!(
            partition1(&mbr(0x0c, 2048, fits + 1), CARD),
            Err(WrongFormat::BeyondCard)
        );
        assert_eq!(
            partition1(&mbr(0x0c, u32::MAX, u32::MAX), CARD),
            Err(WrongFormat::BeyondCard)
        );
    }
}
