//! Selection-highlight mesh builders over a body through the neutral
//! `Body` occurrence doors (the GPU upload + viewport clip stay in
//! `rcad-render`).

use std::collections::HashSet;
use std::ops::Range;

use glam::DVec3;

use crate::display_mesh::Tessellation;
use crate::geom_value::CurveValue;
use crate::Body;

/// Upper bound on the number of vertex dots drawn (the overlay stays
/// interactive on dense models; the survivors are evenly strided).
const MAX_VERTEX_DOTS: usize = 20_000;

fn to_f32(p: DVec3) -> [f32; 3] {
    [p.x as f32, p.y as f32, p.z as f32]
}

/// Drop non-finite points and consecutive duplicates (a wired loop's
/// consecutive edges share an endpoint; a closed edge repeats its start).
fn clean_polyline(points: &[DVec3], eps: f64) -> Vec<DVec3> {
    let mut out: Vec<DVec3> = Vec::with_capacity(points.len());
    for &p in points {
        if !p.is_finite() {
            continue;
        }
        match out.last() {
            Some(q) if q.distance(p) <= eps => {}
            _ => out.push(p),
        }
    }
    out
}

/// Chain the per-edge boundary polylines of one face into closed-ish loops
/// by matching endpoints (edge sample orientation is not guaranteed, so
/// either end of the next polyline may attach).
fn assemble_boundary_loops(polylines: &[Vec<DVec3>], eps: f64) -> Vec<Vec<DVec3>> {
    let mut remaining: Vec<Vec<DVec3>> = polylines
        .iter()
        .map(|poly| clean_polyline(poly, eps))
        .filter(|poly| poly.len() >= 2)
        .collect();
    let mut loops = Vec::new();
    while !remaining.is_empty() {
        let mut chain = remaining.remove(0);
        loop {
            let end = *chain.last().expect("chain is non-empty");
            let start = chain[0];
            if chain.len() >= 3 && end.distance(start) <= eps {
                break;
            }
            let mut next = None;
            for (idx, poly) in remaining.iter().enumerate() {
                let s = poly[0];
                let e = *poly.last().expect("filtered polylines are non-empty");
                if end.distance(s) <= eps {
                    next = Some((idx, false));
                    break;
                }
                if end.distance(e) <= eps {
                    next = Some((idx, true));
                    break;
                }
            }
            let Some((idx, reverse)) = next else {
                break;
            };
            let poly = remaining.remove(idx);
            if reverse {
                chain.extend(poly.iter().rev().skip(1).copied());
            } else {
                chain.extend(poly.iter().skip(1).copied());
            }
        }
        if chain.len() >= 3
            && chain[0].distance(*chain.last().expect("chain is non-empty")) <= eps
        {
            chain.pop();
        }
        if chain.len() >= 3 {
            loops.push(chain);
        }
    }
    loops
}

/// Projected polygon area (Newell's form; translation invariant).
fn loop_area_score(points: &[DVec3]) -> f64 {
    let n = points.len();
    if n < 3 {
        return 0.0;
    }
    let mut acc = DVec3::ZERO;
    for i in 0..n {
        acc += points[i].cross(points[(i + 1) % n]);
    }
    acc.length() * 0.5
}

/// The face boundary's outer loop: all boundary-sample loops chained, the
/// one enclosing the largest area picked (inner-hole loops are smaller).
fn outer_boundary_loop(samples: &[Vec<DVec3>]) -> Vec<DVec3> {
    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    let mut any = false;
    for poly in samples {
        for &p in poly {
            if p.is_finite() {
                min = min.min(p);
                max = max.max(p);
                any = true;
            }
        }
    }
    if !any {
        return Vec::new();
    }
    let diag = (max - min).length();
    let eps = if diag.is_finite() {
        (diag * 1e-7).max(1e-9)
    } else {
        1e-7
    };
    let loops = assemble_boundary_loops(samples, eps);
    let Some(outer) = loops.iter().max_by(|a, b| {
        loop_area_score(a.as_slice()).total_cmp(&loop_area_score(b.as_slice()))
    }) else {
        return Vec::new();
    };
    outer.clone()
}

pub fn merge_meshes(meshes: &[&Tessellation]) -> Option<Tessellation> {
    if meshes.is_empty() {
        return None;
    }

    let total_nodes = meshes.iter().map(|mesh| mesh.nodes.len()).sum();
    let total_indices = meshes.iter().map(|mesh| mesh.indices.len()).sum();
    let total_line_indices = meshes.iter().map(|mesh| mesh.line_indices.len()).sum();
    let total_seam_line_indices = meshes.iter().map(|mesh| mesh.seam_line_indices.len()).sum();

    if total_nodes == 0
        || (total_indices == 0 && total_line_indices == 0 && total_seam_line_indices == 0)
    {
        return None;
    }

    let mut nodes = Vec::with_capacity(total_nodes);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(total_nodes);
    let mut indices = Vec::with_capacity(total_indices);
    let mut line_indices = Vec::with_capacity(total_line_indices);
    let mut seam_line_indices = Vec::with_capacity(total_seam_line_indices);
    let mut face_ranges: Vec<Range<usize>> = Vec::new();
    let mut node_offset = 0u32;
    let mut index_offset = 0usize;

    for mesh in meshes {
        nodes.extend_from_slice(&mesh.nodes);
        normals.extend_from_slice(&mesh.normals);
        indices.extend(mesh.indices.iter().map(|index| index + node_offset));
        line_indices.extend(mesh.line_indices.iter().map(|index| index + node_offset));
        seam_line_indices.extend(
            mesh.seam_line_indices
                .iter()
                .map(|index| index + node_offset),
        );
        // Face sub-ranges shift by the accumulated index-array positions.
        face_ranges.extend(
            mesh.face_ranges
                .iter()
                .map(|r| (r.start + index_offset)..(r.end + index_offset)),
        );
        node_offset += mesh.nodes.len() as u32;
        index_offset += mesh.indices.len();
    }

    // If only some meshes had normals fill missing entries with zero.
    normals.resize(nodes.len(), [0.0, 0.0, 0.0]);

    Some(Tessellation {
        nodes,
        indices,
        line_indices,
        seam_line_indices,
        uvs: Vec::new(),
        normals,
        face_ranges,
    })
}

pub fn build_face_highlight_mesh(body: &Body, face_index: usize) -> Option<Tessellation> {
    build_faces_highlight_mesh(body, &[face_index])
}

pub fn build_faces_highlight_mesh(body: &Body, face_indices: &[usize]) -> Option<Tessellation> {
    if face_indices.is_empty() {
        return None;
    }

    let occurrences = body.occurrences().ok()?;
    let mut selected: Vec<usize> = face_indices.iter().copied().collect();
    selected.sort_unstable();
    selected.dedup();

    let mut nodes: Vec<[f32; 3]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    for face_index in selected {
        let Some(face_occ) = occurrences.faces.get(face_index).copied() else {
            continue;
        };
        let Ok(samples) = body.occurrence_face_boundary_samples(face_occ, 8) else {
            continue;
        };
        let outer = outer_boundary_loop(&samples);
        if outer.len() < 3 {
            continue;
        }
        let base = nodes.len() as u32;
        for &p in &outer {
            nodes.push(to_f32(p));
        }
        // Fan triangulation of the outer loop (matching the wire-vertex fan
        // the fill overlay has always used).
        for i in 1..(outer.len() - 1) {
            indices.push(base);
            indices.push(base + i as u32);
            indices.push(base + (i + 1) as u32);
        }
    }

    if indices.is_empty() {
        return None;
    }

    Some(Tessellation {
        nodes,
        indices,
        line_indices: Vec::new(),
        seam_line_indices: Vec::new(),
        uvs: Vec::new(),
        normals: Vec::new(),
        // Highlight overlays carry no face partition (overlay triangles only).
        face_ranges: Vec::new(),
    })
}

pub fn build_edge_highlight_mesh(body: &Body, edge_index: usize) -> Option<Tessellation> {
    build_edges_highlight_mesh(body, &[edge_index])
}

pub fn build_edges_highlight_mesh(body: &Body, edge_indices: &[usize]) -> Option<Tessellation> {
    if edge_indices.is_empty() {
        return None;
    }

    let occurrences = body.occurrences().ok()?;
    let mut selected: Vec<usize> = edge_indices.iter().copied().collect();
    selected.sort_unstable();
    selected.dedup();

    let two_pi = 2.0 * std::f64::consts::PI;
    let mut nodes: Vec<[f32; 3]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();

    for edge_index in selected {
        let Some(edge_occ) = occurrences.edges.get(edge_index).copied() else {
            continue;
        };
        // The neutral curve row is local; the occurrence's world placement
        // composes it into the body's frame.
        let Some((curve, range)) = body.occurrence_edge_curve(edge_occ).ok().flatten() else {
            continue;
        };
        let placed = curve.placed(edge_occ.world);
        let (a0, a1) = {
            let (mut a0, mut a1) = (range[0], range[1]);
            let periodic = matches!(
                &placed,
                CurveValue::Circle { .. } | CurveValue::Ellipse { .. }
            );
            if periodic && (a1 - a0).abs() < 1e-12 {
                // Periodic carrier with a degenerate stored range: sweep the
                // full turn.
                a0 = 0.0;
                a1 = two_pi;
            }
            (a0, a1)
        };
        if !a0.is_finite() || !a1.is_finite() || (a1 - a0).abs() < 1e-14 {
            continue;
        }
        let segments = match &placed {
            CurveValue::Line { .. } => 1usize,
            CurveValue::Circle { .. } | CurveValue::Ellipse { .. } => 32,
            _ => 24,
        };
        let mut pts: Vec<DVec3> = Vec::with_capacity(segments + 1);
        let mut ok = true;
        for k in 0..=segments {
            let t = a0 + (a1 - a0) * (k as f64 / segments as f64);
            match placed.point_at(t) {
                Some(p) if p.is_finite() => pts.push(p),
                _ => {
                    ok = false;
                    break;
                }
            }
        }
        if !ok || pts.len() < 2 {
            // Free-form carriers (B-spline / Bezier / trimmed / other) have no
            // analytic point evaluation; skip that edge gracefully.
            continue;
        }
        let base = nodes.len() as u32;
        for &p in &pts {
            nodes.push(to_f32(p));
        }
        for k in 0..(pts.len() - 1) as u32 {
            indices.push(base + k);
            indices.push(base + k + 1);
        }
    }

    if indices.is_empty() {
        return None;
    }

    Some(Tessellation {
        nodes,
        indices,
        line_indices: Vec::new(),
        seam_line_indices: Vec::new(),
        uvs: Vec::new(),
        normals: Vec::new(),
        // Highlight overlays carry no face partition (overlay triangles only).
        face_ranges: Vec::new(),
    })
}

/// Line list (`Tessellation::indices` pairs) tracing each selected face's
/// outer and inner wires.
///
/// Used in wireframe display so face selection/hover is visible without
/// filled triangles. Shared edges between two selected faces are drawn once
/// (canonical quantized segment endpoints de-duplicate them).
pub fn build_faces_selection_outline_mesh(
    body: &Body,
    face_indices: &[usize],
) -> Option<Tessellation> {
    if face_indices.is_empty() {
        return None;
    }

    let occurrences = body.occurrences().ok()?;
    let mut selected: Vec<usize> = face_indices.iter().copied().collect();
    selected.sort_unstable();
    selected.dedup();

    let mut polylines: Vec<Vec<DVec3>> = Vec::new();
    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    let mut any = false;
    for face_index in selected {
        let Some(face_occ) = occurrences.faces.get(face_index).copied() else {
            continue;
        };
        let Ok(samples) = body.occurrence_face_boundary_samples(face_occ, 8) else {
            continue;
        };
        for sample in samples {
            if sample.is_empty() {
                continue;
            }
            for &p in &sample {
                if p.is_finite() {
                    min = min.min(p);
                    max = max.max(p);
                    any = true;
                }
            }
            polylines.push(sample);
        }
    }
    if !any || polylines.is_empty() {
        return None;
    }

    let diag = (max - min).length();
    let eps = if diag.is_finite() && diag > 0.0 {
        (diag * 1e-6).max(1e-9)
    } else {
        1e-7
    };
    let inv = 1.0 / eps;
    let quantize = |p: DVec3| -> [i64; 3] {
        [
            ((p.x - min.x) * inv).round() as i64,
            ((p.y - min.y) * inv).round() as i64,
            ((p.z - min.z) * inv).round() as i64,
        ]
    };

    let mut seen: HashSet<([i64; 3], [i64; 3])> = HashSet::new();
    let mut nodes: Vec<[f32; 3]> = Vec::new();
    let mut indices: Vec<u32> = Vec::new();
    for sample in &polylines {
        let pts = clean_polyline(sample, eps);
        for pair in pts.windows(2) {
            let a = pair[0];
            let b = pair[1];
            if a.distance(b) <= eps {
                continue;
            }
            let ka = quantize(a);
            let kb = quantize(b);
            if ka == kb {
                continue;
            }
            let key = if ka <= kb { (ka, kb) } else { (kb, ka) };
            if !seen.insert(key) {
                continue;
            }
            let base = nodes.len() as u32;
            nodes.push(to_f32(a));
            nodes.push(to_f32(b));
            indices.push(base);
            indices.push(base + 1);
        }
    }

    if indices.is_empty() {
        None
    } else {
        Some(Tessellation {
            nodes,
            indices,
            line_indices: Vec::new(),
            seam_line_indices: Vec::new(),
            uvs: Vec::new(),
            normals: Vec::new(),
            // Selection outlines carry no face partition (line list only).
            face_ranges: Vec::new(),
        })
    }
}

/// Build visible 3D vertex dots as tiny octahedrons.
///
/// This is used by Creator overlays to make edge endpoint targeting easier.
/// Only topological vertex occurrences are considered; sampled polyline
/// points are excluded.
pub fn build_vertex_dots_mesh(body: &Body) -> Option<Tessellation> {
    let occurrences = body.occurrences().ok()?;
    if occurrences.vertices.is_empty() {
        return None;
    }
    let mut raw: Vec<DVec3> = Vec::with_capacity(occurrences.vertices.len());
    for vertex_occ in &occurrences.vertices {
        if let Some(p) = body.occurrence_vertex_point(*vertex_occ).ok().flatten() {
            if p.is_finite() {
                raw.push(p);
            }
        }
    }
    if raw.is_empty() {
        return None;
    }

    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    for &p in &raw {
        min = min.min(p);
        max = max.max(p);
    }
    let diag = (max - min).length();
    if !diag.is_finite() {
        return None;
    }
    let eps = (diag * 1e-7).max(1e-9);
    let mut seen: HashSet<[i64; 3]> = HashSet::new();
    let mut points: Vec<DVec3> = Vec::with_capacity(raw.len());
    for p in raw {
        let key = [
            ((p.x - min.x) / eps).round() as i64,
            ((p.y - min.y) / eps).round() as i64,
            ((p.z - min.z) / eps).round() as i64,
        ];
        if seen.insert(key) {
            points.push(p);
        }
    }
    if points.is_empty() {
        return None;
    }

    // Keep dots visible across scales while avoiding excessive overlap.
    let r = (diag * 0.006).clamp(0.01, 0.5) as f32;
    let dot_count = points.len().min(MAX_VERTEX_DOTS);
    let step = points.len().div_ceil(dot_count.max(1));

    let mut nodes: Vec<[f32; 3]> = Vec::with_capacity(dot_count * 6);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(dot_count * 6);
    let mut indices: Vec<u32> = Vec::with_capacity(dot_count * 8 * 3);

    for (i, &pt) in points.iter().enumerate() {
        if i % step != 0 {
            continue;
        }
        if nodes.len() >= dot_count * 6 {
            break;
        }
        let c = glam::Vec3::new(pt.x as f32, pt.y as f32, pt.z as f32);
        let px = c + glam::Vec3::X * r;
        let mx = c - glam::Vec3::X * r;
        let py = c + glam::Vec3::Y * r;
        let my = c - glam::Vec3::Y * r;
        let pz = c + glam::Vec3::Z * r;
        let mz = c - glam::Vec3::Z * r;

        let base = nodes.len() as u32;
        let pts = [px, mx, py, my, pz, mz];
        for p in pts {
            nodes.push(p.to_array());
            normals.push((p - c).normalize_or_zero().to_array());
        }

        // Octahedron faces.
        let top = base + 4;
        let bottom = base + 5;
        let right = base;
        let left = base + 1;
        let front = base + 2;
        let back = base + 3;
        indices.extend_from_slice(&[
            top, right, front, top, front, left, top, left, back, top, back, right, bottom, front,
            right, bottom, left, front, bottom, back, left, bottom, right, back,
        ]);
    }

    if indices.is_empty() {
        return None;
    }

    Some(Tessellation {
        nodes,
        indices,
        line_indices: Vec::new(),
        seam_line_indices: Vec::new(),
        uvs: Vec::new(),
        normals,
        // Vertex dots carry no face partition (overlay triangles only).
        face_ranges: Vec::new(),
    })
}
