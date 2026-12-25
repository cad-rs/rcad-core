//! Drafted extrude on the OCCT chain: taper the walls of a straight prism
//! by offsetting the base profile wire in its plane and lofting the base and
//! offset top wires through `BRepOffsetAPI_ThruSections`.
//!
//! The profile must be planar and the extrusion direction normal to that
//! plane (the solidcore taper form's contract). The signed angle follows the
//! crate sign convention: positive inner (top profile inset), negative outer
//! (outset). The OCCT lane offsets closed straight-sided loops (miter corners)
//! and full circles; mixed line/arc outlines are refused structurally.

use crate::{Body, GeometryError, ProfileSegment};
use glam::DVec3;

pub(crate) fn extrude_draft_occt(
    profile: &[ProfileSegment],
    direction: DVec3,
    depth: f64,
    draft_angle_deg: f64,
) -> Result<Body, GeometryError> {
    if !depth.is_finite() || depth <= 0.0 {
        return Err(GeometryError::Invalid(
            "extrude draft: depth must be finite and positive".into(),
        ));
    }
    let dir = direction.normalize_or_zero();
    if !dir.is_finite() || dir.length_squared() < 0.5 {
        return Err(GeometryError::Invalid(
            "extrude draft: direction must be non-zero".into(),
        ));
    }
    if !draft_angle_deg.is_finite()
        || draft_angle_deg.abs() < 1.0e-9
        || draft_angle_deg.abs() >= 89.0
    {
        return Err(GeometryError::Invalid(
            "extrude draft: draft angle must be finite and strictly between -89 and 89 degrees"
                .into(),
        ));
    }
    if profile.is_empty() {
        return Err(GeometryError::Invalid(
            "extrude draft: profile is empty".into(),
        ));
    }
    let patch = Body::patch_profile(profile)?;
    let (face_normal, _) = crate::direct_edit::face_outward_plane(&patch).ok_or_else(|| {
        GeometryError::Invalid("extrude draft: profile does not fill a planar face".into())
    })?;
    let face_normal = face_normal.normalize();
    if dir.dot(face_normal).abs() < 1.0 - 1.0e-6 {
        return Err(GeometryError::Invalid(
            "extrude draft: extrusion direction must be normal to the profile plane".into(),
        ));
    }
    // Positive draft insets the top profile by depth * tan(angle); negative
    // draft outsets it.
    let inset = depth * draft_angle_deg.to_radians().tan();
    if let Some(circle) = full_circle(profile) {
        let top_radius = circle.radius - inset;
        if top_radius <= 1.0e-7 {
            return Err(GeometryError::Invalid(
                "extrude draft: the drafted circle closes before the top".into(),
            ));
        }
        let out = Body::cone(
            circle.center,
            dir,
            circle.x_dir,
            circle.radius,
            top_radius,
            depth,
        )
        .map_err(|e| GeometryError::Failed(format!("extrude draft: cone: {e}")))?;
        let volume = out.volume();
        if !volume.is_finite() || volume <= 0.0 {
            return Err(GeometryError::Failed(format!(
                "extrude draft: the drafted cone has invalid volume {volume}"
            )));
        }
        return Ok(out);
    }
    let top_segments = offset_profile(profile, dir, depth, inset)?;
    let base = Body::thrivima_wire_body(profile)?;
    let top = Body::thrivima_wire_body(&top_segments)?;
    let out = Body::loft(&[base, top], true, true)
        .map_err(|e| GeometryError::Failed(format!("extrude draft: loft: {e}")))?;
    let volume = out.volume();
    if !volume.is_finite() || volume <= 0.0 {
        return Err(GeometryError::Failed(format!(
            "extrude draft: the drafted solid has invalid volume {volume}"
        )));
    }
    Ok(out)
}

struct FullCircle {
    center: DVec3,
    x_dir: DVec3,
    radius: f64,
}

fn full_circle(profile: &[ProfileSegment]) -> Option<FullCircle> {
    let [ProfileSegment::Arc {
        p0,
        p1,
        center,
        x_dir,
        y_dir,
        radius,
        t0,
        t1,
        ..
    }] = profile
    else {
        return None;
    };
    let tau = std::f64::consts::TAU;
    if p0.distance(*p1) > 1.0e-7 * radius.max(1.0)
        || ((*t1 - *t0).abs() - tau).abs() > 1.0e-6
    {
        return None;
    }
    let point = |t: f64| {
        *center + *x_dir * (radius * t.cos()) + *y_dir * (radius * t.sin())
    };
    if point(*t0).distance(*p0) > 1.0e-6 * radius.max(1.0)
        || point(*t0 + tau).distance(*p0) > 1.0e-6 * radius.max(1.0)
    {
        return None;
    }
    Some(FullCircle {
        center: *center,
        x_dir: *x_dir,
        radius: *radius,
    })
}

fn offset_profile(
    profile: &[ProfileSegment],
    dir: DVec3,
    depth: f64,
    inset: f64,
) -> Result<Vec<ProfileSegment>, GeometryError> {
    let shift = dir * depth;
    let mut lines: Vec<(DVec3, DVec3)> = Vec::with_capacity(profile.len());
    for seg in profile {
        match seg {
            ProfileSegment::Line { p0, p1 } => {
                let d = *p1 - *p0;
                let len = d.length();
                if !len.is_finite() || len <= 1.0e-9 {
                    return Err(GeometryError::Invalid(
                        "extrude draft: profile has a zero-length line".into(),
                    ));
                }
                lines.push((*p0, d / len));
            }
            _ => {
                return Err(GeometryError::Invalid(
                    "extrude draft: OCCT drafted extrude supports closed straight-sided loops and full circles"
                        .into(),
                ))
            }
        }
    }
    let area = loop_area(&lines, dir);
    if !area.is_finite() || area.abs() <= 1.0e-9 {
        return Err(GeometryError::Invalid(
            "extrude draft: profile loop has no area".into(),
        ));
    }
    let orient = area.signum();
    let n = lines.len();
    let offset_lines: Vec<(DVec3, DVec3)> = lines
        .iter()
        .map(|&(p0, t)| {
            let left = dir.cross(t);
            if left.length_squared() < 0.5 {
                return Err(GeometryError::Invalid(
                    "extrude draft: profile is not planar normal to the extrusion direction"
                        .into(),
                ));
            }
            let inward = left.normalize() * orient;
            Ok((p0 + inward * inset, t))
        })
        .collect::<Result<Vec<_>, GeometryError>>()?;
    let mut corners: Vec<DVec3> = Vec::with_capacity(n);
    for i in 0..n {
        let (o1, d1) = offset_lines[(i + n - 1) % n];
        let (o2, d2) = offset_lines[i];
        let d1 = d1;
        let d2 = d2;
        let denom = d1.cross(d2).dot(dir);
        let corner = if denom.abs() <= 1.0e-12 {
            // Collinear adjacent edges share the same offset line.
            o2
        } else {
            let delta = o2 - o1;
            let s = delta.cross(d2).dot(dir) / denom;
            o1 + d1 * s
        };
        if !corner.is_finite() {
            return Err(GeometryError::Invalid(
                "extrude draft: profile corner became non-finite".into(),
            ));
        }
        corners.push(corner);
    }
    let mut top_segments = Vec::with_capacity(n);
    for i in 0..n {
        let p0 = corners[i] + shift;
        let p1 = corners[(i + 1) % n] + shift;
        if (p1 - p0).length() <= 1.0e-9 {
            return Err(GeometryError::Invalid(
                "extrude draft: the drafted profile collapsed".into(),
            ));
        }
        top_segments.push(ProfileSegment::Line { p0, p1 });
    }
    Ok(top_segments)
}

fn loop_area(lines: &[(DVec3, DVec3)], normal: DVec3) -> f64 {
    let helper = if normal.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let e1 = {
        let a = normal.cross(helper);
        a.normalize()
    };
    let e2 = normal.cross(e1);
    let pts: Vec<(f64, f64)> = lines
        .iter()
        .map(|&(p, _)| (p.dot(e1), p.dot(e2)))
        .collect();
    let mut area = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        area += a.0 * b.1 - b.0 * a.1;
    }
    0.5 * area
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rectangle_profile() -> Vec<ProfileSegment> {
        let corners = [
            DVec3::new(100.0, -5.0, 0.0),
            DVec3::new(110.0, -5.0, 0.0),
            DVec3::new(110.0, 5.0, 0.0),
            DVec3::new(100.0, 5.0, 0.0),
        ];
        (0..4)
            .map(|i| ProfileSegment::Line {
                p0: corners[i],
                p1: corners[(i + 1) % 4],
            })
            .collect()
    }

    fn circle_profile() -> Vec<ProfileSegment> {
        let radius = 5.0;
        let tau = std::f64::consts::TAU;
        let pt = |t: f64| DVec3::new(radius * t.cos(), radius * t.sin(), 0.0);
        vec![ProfileSegment::Arc {
            p0: pt(0.0),
            p1: pt(tau),
            center: DVec3::ZERO,
            normal: DVec3::Z,
            x_dir: DVec3::X,
            y_dir: DVec3::Y,
            radius,
            t0: 0.0,
            t1: tau,
        }]
    }

    #[test]
    fn drafted_pad_matches_the_analytic_taper() {
        let t = 5.0f64.to_radians().tan();
        let expected = 1000.0 + 2000.0 * t + (4000.0 / 3.0) * t * t;
        let out = extrude_draft_occt(&rectangle_profile(), DVec3::Z, 10.0, -5.0)
            .expect("drafted rectangle");
        assert!(
            (out.volume() - expected).abs() < 1e-5 * expected,
            "drafted rectangle volume {} vs {expected}",
            out.volume()
        );
        let want_inner = 1000.0 - 2000.0 * t + (4000.0 / 3.0) * t * t;
        let inner = extrude_draft_occt(&rectangle_profile(), DVec3::Z, 10.0, 5.0)
            .expect("drafted rectangle inner");
        assert!(
            (inner.volume() - want_inner).abs() < 1e-5 * want_inner,
            "drafted rectangle inner volume {} vs {want_inner}",
            inner.volume()
        );
    }

    #[test]
    fn drafted_circle_matches_the_cone_frustum() {
        let radius = 5.0;
        let depth = 10.0;
        let t = 5.0f64.to_radians().tan();
        let r_top = radius + depth * t;
        let expected = std::f64::consts::PI * depth / 3.0
            * (radius * radius + radius * r_top + r_top * r_top);
        let out = extrude_draft_occt(&circle_profile(), DVec3::Z, depth, -5.0)
            .expect("drafted circle");
        assert!(
            (out.volume() - expected).abs() < 1e-4 * expected,
            "drafted circle volume {} vs {expected}",
            out.volume()
        );
    }
}
