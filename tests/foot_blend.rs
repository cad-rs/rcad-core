//! The SolidCore foot-blend door: a bead solid along an inside-corner edge of
//! an L-shaped body.

use glam::DVec3;
use rcad_core::{Body, BoolOp};

fn l_shape() -> Body {
    let plate = Body::solidcore_box(20.0, 10.0, 2.0).expect("plate");
    let wall = Body::solidcore_box(2.0, 10.0, 12.0).expect("wall");
    plate.boolean(&wall, BoolOp::Union).expect("L union")
}

fn inside_edge(body: &Body) -> usize {
    let a = DVec3::new(2.0, 0.0, 2.0);
    let b = DVec3::new(2.0, 10.0, 2.0);
    body.edges()
        .iter()
        .position(|edge| {
            let (Some(p), Some(q)) = (body.vertex_point(edge.start), body.vertex_point(edge.end))
            else {
                return false;
            };
            (p.distance(a) < 1e-6 && q.distance(b) < 1e-6)
                || (p.distance(b) < 1e-6 && q.distance(a) < 1e-6)
        })
        .expect("the inside corner edge")
}

#[test]
fn a_chord_bead_runs_along_the_inside_edge() {
    let body = l_shape();
    let edge = inside_edge(&body);
    let bead = body.solidcore_foot_blend(edge, [1.0, 1.0], 0.0).expect("foot blend");
    let volume = bead.volume();
    // Chord section: half a 1 x 1 square, along the 10 mm edge.
    assert!((volume - 5.0).abs() < 0.2, "chord bead volume {volume}");
    let [lo, hi] = bead.bounding_box().expect("bbox");
    assert!(lo.y.abs() < 1e-4 && (hi.y - 10.0).abs() < 1e-4, "bead spans the edge y {lo} {hi}");
}

#[test]
fn an_arced_bead_carries_the_sagitta() {
    let body = l_shape();
    let edge = inside_edge(&body);
    let chord = body.solidcore_foot_blend(edge, [1.0, 1.0], 0.0).expect("chord bead");
    let arc = body.solidcore_foot_blend(edge, [1.0, 1.0], 0.2).expect("arc bead");
    assert!(arc.volume() > chord.volume(), "an arc rises above the chord");
}

#[test]
fn foot_blend_refuses_bad_inputs() {
    let body = l_shape();
    let edge = inside_edge(&body);
    assert!(body.solidcore_foot_blend(edge, [0.0, 1.0], 0.0).is_err());
    assert!(body.solidcore_foot_blend(edge, [1.0, 1.0], f64::NAN).is_err());
    assert!(body.solidcore_foot_blend(999, [1.0, 1.0], 0.0).is_err());
    let occt = Body::box_solid(10.0, 10.0, 10.0).expect("occt box");
    assert!(occt.solidcore_foot_blend(0, [1.0, 1.0], 0.0).is_err());
}
