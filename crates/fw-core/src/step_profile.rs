pub const PHASES: usize = 8;
pub const WORDS: usize = PHASES / 2;

pub fn fold(word: u32, phase: usize, took_us: u32) -> u32 {
    let (low_us, high_us) = split(word);
    let took_us = took_us.min(u32::from(u16::MAX));
    if phase % 2 == 1 {
        high_us.max(took_us) << 16 | low_us
    } else {
        high_us << 16 | low_us.max(took_us)
    }
}

pub fn split(word: u32) -> (u32, u32) {
    (word & u32::from(u16::MAX), word >> 16)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fold_keeps_the_longest_of_each_half_and_leaves_the_other_half_alone() {
        let w = fold(0, 0, 120);
        assert_eq!(split(w), (120, 0));
        let w = fold(w, 1, 45);
        assert_eq!(split(w), (120, 45));
        let w = fold(w, 2, 80);
        assert_eq!(split(w), (120, 45));
        let w = fold(w, 3, 300);
        assert_eq!(split(w), (120, 300));
        let w = fold(w, 0, 200_000);
        assert_eq!(split(w), (u32::from(u16::MAX), 300));
        assert_ne!(split(fold(w, 1, 301)), (u32::from(u16::MAX), 300));
    }
}
