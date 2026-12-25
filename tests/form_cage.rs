//! Editable form control cages (the prototype family's authoring object).

use glam::DVec3;
use rcad_core::Body;
use rcad_core::solidcore::FormCage;

fn box_cage() -> FormCage {
    Body::solidcore_form_cage_build("box", 40.0, 30.0, 20.0, &[]).expect("box cage")
}

#[test]
fn a_box_cage_has_eight_points_six_quads_and_twelve_edges() {
    let cage = box_cage();
    assert_eq!(cage.points.len(), 8);
    assert_eq!(cage.faces.len(), 6);
    let report = Body::solidcore_form_cage_report(&cage, &[]);
    assert_eq!(report.points, 8);
    assert_eq!(report.faces, 6);
    assert_eq!(report.edges, 12);
    assert_eq!(report.boundary_edges, 0, "a closed box has no boundary");
    assert_eq!(report.non_manifold_edges, 0);
    assert_eq!(report.degenerate_faces, 0);
    assert_eq!(report.min_point, [-20.0, -15.0, -10.0]);
    assert_eq!(report.max_point, [20.0, 15.0, 10.0]);
}

#[test]
fn refining_the_cage_subdivides_points_faces_and_edges() {
    let cage = box_cage();
    let refined = Body::solidcore_form_cage_refine(&cage).expect("refine");
    // One Catmull-Clark step on a cube: 8 + 12 edge points + 6 face points.
    assert_eq!(refined.points.len(), 26);
    assert_eq!(refined.faces.len(), 24);
    let report = Body::solidcore_form_cage_report(&refined, &[]);
    assert_eq!(report.edges, 48);
    assert_eq!(report.boundary_edges, 0);
    assert_eq!(report.non_manifold_edges, 0);
}

#[test]
fn a_cage_body_matches_the_box_at_level_zero_and_shrinks_when_smoothed() {
    let cage = box_cage();
    let exact = Body::solidcore_form_from_cage(&cage, 0, &[]).expect("level 0");
    assert!(
        (exact.volume() - 40.0 * 30.0 * 20.0).abs() < 1.0e-6,
        "level 0 is the authored cage: {}",
        exact.volume()
    );
    let smooth = Body::solidcore_form_from_cage(&cage, 2, &[]).expect("level 2");
    assert!(
        smooth.volume() < exact.volume(),
        "smoothing shrinks the limit surface: {} vs {}",
        smooth.volume(),
        exact.volume()
    );
}

#[test]
fn creasing_every_cage_edge_keeps_more_volume_than_a_smooth_cage() {
    let cage = box_cage();
    let smooth = Body::solidcore_form_from_cage(&cage, 2, &[]).expect("smooth");
    let mut creases = Vec::new();
    for face in &cage.faces {
        for i in 0..face.len() {
            let a = face[i];
            let b = face[(i + 1) % face.len()];
            creases.push((a.min(b), a.max(b), 10.0));
        }
    }
    creases.sort_by_key(|&(a, b, _)| (a, b));
    creases.dedup_by_key(|entry| (entry.0, entry.1));    let creased = Body::solidcore_form_from_cage(&cage, 2, &creases).expect("creased");
    assert!(
        creased.volume() > smooth.volume(),
        "creased {} should exceed smooth {}",
        creased.volume(),
        smooth.volume()
    );
    let report = Body::solidcore_form_cage_report(&cage, &creases);
    assert_eq!(report.creases, 12);
}

#[test]
fn topology_edits_split_edges_faces_and_vertices() {
    let cage = box_cage();
    // Split one edge: 8 + 1 shared midpoint = 9 points; each of the two
    // adjacent quads fans into 3 triangles: 6 - 2 + 6 = 10 faces; 12 + 1
    // (split edge) + 4 (two fan edges per face) = 17 edges.
    let split = Body::solidcore_form_cage_insert_edge(&cage, (0, 1)).expect("insert edge");
    assert_eq!(split.points.len(), 9);
    assert_eq!(split.faces.len(), 10);
    let report = Body::solidcore_form_cage_report(&split, &[]);
    assert_eq!(report.edges, 17);
    assert_eq!(report.boundary_edges, 0, "splitting a closed cage stays closed");
    assert_eq!(report.non_manifold_edges, 0);

    // Insert a face point: the quad fans into four triangles.
    let fanned = Body::solidcore_form_cage_insert_face_point(&cage, 0).expect("insert point");
    assert_eq!(fanned.points.len(), 9);
    assert_eq!(fanned.faces.len(), 9);
    assert_eq!(
        fanned.faces.iter().filter(|face| face.len() == 3).count(),
        4,
        "the selected quad becomes four triangles"
    );

    // Set one control's absolute position.
    let mut moved = cage.clone();
    Body::solidcore_form_cage_set_vertex(&mut moved, 0, DVec3::ZERO).expect("set vertex");
    assert_eq!(moved.points[0], DVec3::ZERO);

    // Unweld a corner: one copy per incident face (3 faces -> 2 copies).
    let unwelded = Body::solidcore_form_cage_unweld(&cage, 0).expect("unweld");
    assert_eq!(unwelded.points.len(), 10);
    let report = Body::solidcore_form_cage_report(&unwelded, &[]);
    assert!(
        report.boundary_edges > 0,
        "unwelding opens the cage: {} boundary edges",
        report.boundary_edges
    );

    // An edge ring whose parallel edges share a face is refused (v1).
    assert!(Body::solidcore_form_cage_insert_loop(&cage, (0, 1), 0.99).is_err());
    // Bad authors.
    assert!(Body::solidcore_form_cage_insert_edge(&cage, (0, 99)).is_err());
    assert!(Body::solidcore_form_cage_insert_face_point(&cage, 99).is_err());
    assert!(Body::solidcore_form_cage_unweld(&cage, 99).is_err());
}

#[test]
#[test]
fn prototype_tools_transform_pull_project_and_report() {
    let cage = box_cage();
    // Transform: scale 2 about the origin, then translate +10 in x.
    let scaled = Body::solidcore_form_cage_transform(
        &cage,
        DVec3::new(10.0, 0.0, 0.0),
        DVec3::Z,
        0.0,
        2.0,
    )
    .expect("transform");
    let report = Body::solidcore_form_cage_report(&scaled, &[]);
    assert_eq!(report.min_point, [-30.0, -30.0, -20.0]);
    assert_eq!(report.max_point, [50.0, 30.0, 20.0]);

    // Pull the top face (+Z): 8 + 4 points, 6 + 4 faces, volume grows.
    let top = cage
        .faces
        .iter()
        .position(|face| {
            face.iter()
                .all(|&index| cage.points[index].z > 0.0)
        })
        .expect("top face");
    let pulled = Body::solidcore_form_cage_pull(&cage, top, 5.0).expect("pull");
    assert_eq!(pulled.points.len(), 12);
    assert_eq!(pulled.faces.len(), 10);
    let original = Body::solidcore_form_from_cage(&cage, 0, &[]).expect("original");
    let pulled_body = Body::solidcore_form_from_cage(&pulled, 0, &[]).expect("pulled");
    assert!(
        pulled_body.volume() > original.volume(),
        "pulling grows the cage: {} vs {}",
        pulled_body.volume(),
        original.volume()
    );

    // Project onto z = 0: every point lands on the plane.
    let flat = Body::solidcore_form_cage_project_plane(
        &cage,
        DVec3::ZERO,
        DVec3::Z,
    )
    .expect("project");
    assert!(flat.points.iter().all(|point| point.z.abs() < 1.0e-12));

    // Quality and topology reports.
    let quality = Body::solidcore_form_cage_quality(&cage);
    assert_eq!(quality.edges, 12);
    assert_eq!(quality.faces, 6);
    assert!((quality.min_edge - 20.0).abs() < 1.0e-9);
    assert!((quality.max_edge - 40.0).abs() < 1.0e-9);
    let topology = Body::solidcore_form_cage_topology(&cage);
    assert_eq!((topology.points, topology.edges, topology.faces), (8, 12, 6));
    assert_eq!(topology.euler, 2);
    assert_eq!(topology.boundary_loops, 0);
    assert_eq!(topology.genus, Some(0), "a box is a sphere");
    let unwelded = Body::solidcore_form_cage_unweld(&cage, 0).expect("unweld");
    let topology = Body::solidcore_form_cage_topology(&unwelded);
    assert!(topology.boundary_loops > 0);
    assert_eq!(topology.genus, None, "an open surface has no genus");

    // Bad authors.
    assert!(Body::solidcore_form_cage_transform(&cage, DVec3::ZERO, DVec3::ZERO, 10.0, 1.0).is_err());
    assert!(Body::solidcore_form_cage_transform(&cage, DVec3::ZERO, DVec3::Z, 0.0, 0.0).is_err());
    assert!(Body::solidcore_form_cage_pull(&cage, 99, 1.0).is_err());
    assert!(Body::solidcore_form_cage_pull(&cage, top, 0.0).is_err());
    assert!(Body::solidcore_form_cage_project_plane(&cage, DVec3::ZERO, DVec3::ZERO).is_err());
}

#[test]
#[test]
fn matching_a_cage_aligns_centroid_or_bbox() {
    let target = box_cage();
    let mut reference = box_cage();
    for point in &mut reference.points {
        point.x += 100.0;
    }
    let translated =
        Body::solidcore_form_cage_match(&target, &reference, rcad_core::solidcore::FormMatchMode::Translation)
            .expect("translation match");
    let report = Body::solidcore_form_cage_report(&translated, &[]);
    assert!((report.min_point[0] - 80.0).abs() < 1.0e-9, "{:?}", report.min_point);
    assert!((report.max_point[0] - 120.0).abs() < 1.0e-9, "{:?}", report.max_point);

    let fitted =
        Body::solidcore_form_cage_match(&target, &reference, rcad_core::solidcore::FormMatchMode::Bbox)
            .expect("bbox match");
    let report = Body::solidcore_form_cage_report(&fitted, &[]);
    assert_eq!(report.min_point, [80.0, -15.0, -10.0]);
    assert_eq!(report.max_point, [120.0, 15.0, 10.0]);

    let empty = FormCage {
        points: Vec::new(),
        faces: Vec::new(),
    };
    assert!(Body::solidcore_form_cage_match(&empty, &reference, rcad_core::solidcore::FormMatchMode::Translation).is_err());
}

#[test]
#[test]
fn blending_and_repairing_a_cage() {
    let a = box_cage();
    let mut b = box_cage();
    for point in &mut b.points {
        point.x += 10.0;
    }
    let mid = Body::solidcore_form_cage_blend(&a, &b, 0.5).expect("blend");
    assert!((mid.points[0].x - (a.points[0].x + 5.0)).abs() < 1.0e-9);
    let unwelded = Body::solidcore_form_cage_unweld(&a, 0).expect("unweld");
    assert!(Body::solidcore_form_cage_blend(&a, &unwelded, 0.5).is_err());
    assert!(Body::solidcore_form_cage_blend(&a, &b, 1.5).is_err());

    // Repair: a duplicate point and a degenerate face.
    let mut dirty = box_cage();
    dirty.points.push(dirty.points[0]);
    dirty.faces.push(vec![0, 0, 1]);
    let repaired = Body::solidcore_form_cage_repair(&dirty, 1.0e-6);
    assert_eq!(repaired.points.len(), 8, "the duplicate point is merged");
    assert!(
        repaired.faces.iter().all(|face| face.len() >= 3),
        "degenerate faces are dropped"
    );
}

#[test]
fn the_cage_api_rejects_bad_authors() {    let cage = box_cage();    // Out-of-range crease endpoint.    assert!(Body::solidcore_form_from_cage(&cage, 1, &[(0, 99, 10.0)]).is_err());
    // Sharpness outside 0..=10.
    assert!(Body::solidcore_form_from_cage(&cage, 1, &[(0, 1, 11.0)]).is_err());
    // Level budget.
    assert!(Body::solidcore_form_from_cage(&cage, 7, &[]).is_err());
    // Degenerate face (repeated index).
    let mut bad = cage.clone();
    bad.faces[0][1] = bad.faces[0][0];
    assert!(Body::solidcore_form_from_cage(&bad, 1, &[]).is_err());
    // A cage with no faces.
    let empty = FormCage {
        points: vec![DVec3::ZERO],
        faces: Vec::new(),
    };
    assert!(Body::solidcore_form_from_cage(&empty, 1, &[]).is_err());
}
