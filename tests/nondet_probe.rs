//! Temporary probe (delete before commit): the annihilation check with
//! CORRECT geometry — plate spans 0..3, three interior through-holes, the
//! pyrcad simultaneous-tools allocation pattern, 24 iterations.

use rcad_core::Body;
use std::collections::BTreeMap;

#[test]
fn core_level_determinism() {
    let mut hist: BTreeMap<u64, usize> = BTreeMap::new();
    for it in 0..24 {
        let base = Body::box_solid(3.0, 3.0, 3.0).unwrap();
        let tools: Vec<Body> = [(0.5f64, 0.5), (1.5, 1.5), (2.5, 2.5)]
            .iter()
            .map(|(x, y)| {
                let tool = Body::cylinder(
                    glam::DVec3::ZERO,
                    glam::DVec3::Z,
                    glam::DVec3::X,
                    0.05,
                    5.19,
                )
                .unwrap();
                let mut tool = tool.deep_clone();
                tool.apply_transform(glam::DAffine3::from_translation(
                    glam::DVec3::new(*x, *y, -1.0),
                ));
                tool
            })
            .collect();
        let mut cur = base;
        for (i, tool) in tools.iter().enumerate() {
            cur = cur.boolean(tool, rcad_core::BoolOp::Cut).unwrap();
            let v = cur.volume();
            if v < 1.0 {
                println!(
                    "ANNIHILATION iter={it} cut={i} volume={v:.6} faces={}",
                    cur.face_count()
                );
            }
        }
        let v = cur.volume();
        let key = (v * 10000.0).round() as u64;
        *hist.entry(key).or_insert(0) += 1;
    }
    for (k, n) in &hist {
        println!("volume {} x{}", *k as f64 / 10000.0, n);
    }
}
