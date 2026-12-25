use glam::DVec3;
use rcad_core::{Body, ProfileSegment};

fn drafted_box() -> Body {
    let sq = vec![
        ProfileSegment::Line { p0: DVec3::ZERO, p1: DVec3::new(10.0, 0.0, 0.0) },
        ProfileSegment::Line { p0: DVec3::new(10.0, 0.0, 0.0), p1: DVec3::new(10.0, 10.0, 0.0) },
        ProfileSegment::Line { p0: DVec3::new(10.0, 10.0, 0.0), p1: DVec3::new(0.0, 10.0, 0.0) },
        ProfileSegment::Line { p0: DVec3::new(0.0, 10.0, 0.0), p1: DVec3::ZERO },
    ];
    Body::solidcore_extrude_draft(&sq, DVec3::Z, 10.0, 5.0).expect("drafted box")
}

#[test]
fn drafted_planes_of_a_tapered_prism_report_the_draft() {
    let body = drafted_box();
    let planes: Vec<(usize, DVec3)> = (0..body.face_count())
        .filter_map(|i| body.solidcore_face_plane(i).map(|(_, n)| (i, n)))
        .collect();
    let mut pair = None;
    for i in 0..planes.len() {
        for j in i + 1..planes.len() {
            if planes[i].1.dot(planes[j].1) < -0.9 {
                if let Ok(Some(d)) = body.solidcore_drafted_planes(planes[i].0, planes[j].0) {
                    pair = Some(d);
                    break;
                }
            }
        }
        if pair.is_some() {
            break;
        }
    }
    let pair = pair.expect("opposite tapered side faces form a drafted wall");
    assert!(
        pair.draft_degrees > 1.0 && pair.draft_degrees < 90.0,
        "draft {} deg",
        pair.draft_degrees
    );
    assert!(pair.bisector_normal.iter().all(|v| v.is_finite()));
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt");
    assert!(occt.solidcore_drafted_planes(0, 1).is_err());
}

#[test]
fn span_lengths_split_a_box_edge_linearly() {
    let body = Body::solidcore_box(10.0, 6.0, 4.0).expect("box");
    let full = body.solidcore_edge_span_lengths(0, &[(0.0, 1.0)]).expect("full");
    assert_eq!(full.len(), 1);
    assert!(full[0] > 0.0, "{full:?}");
    let half = body.solidcore_edge_span_lengths(0, &[(0.0, 0.5)]).expect("half");
    assert!((half[0] * 2.0 - full[0]).abs() < 1e-6, "{half:?} vs {full:?}");
    let two = body
        .solidcore_edge_span_lengths(0, &[(0.0, 0.25), (0.5, 0.75)])
        .expect("two spans");
    assert_eq!(two.len(), 2);
    assert!((two[0] - two[1]).abs() < 1e-6);
    assert!(body.solidcore_edge_span_lengths(0, &[(0.6, 0.2)]).is_err());
    assert!(body.solidcore_edge_span_lengths(0, &[(0.0, 1.2)]).is_err());
    assert!(body.solidcore_edge_span_lengths(9999, &[(0.0, 1.0)]).is_err());
    let occt = Body::box_solid(10.0, 6.0, 4.0).expect("occt box");
    assert!(occt.solidcore_edge_span_lengths(0, &[(0.0, 1.0)]).is_err());
}
