//! Loft-to-point (apex loft): build a closed solid from a closed planar
//! profile and one apex point off the profile plane. The side walls run from
//! the profile outline to the apex; the base cap is the profile face.
//!
//! SolidCore rides `solidcore_ops::sweep::loft_to_point` (its pyramid/cone
//! builder); OCCT rides `BRepOffsetAPI_ThruSections` over the profile wire
//! and the apex vertex (the same two-section form `chamfer_vertex` uses).

use crate::{Body, GeometryError, ProfileSegment};
use glam::DVec3;

fn validate_profile_apex(profile: &[ProfileSegment], apex: DVec3) -> Result<(), GeometryError> {
    if profile.is_empty() {
        return Err(GeometryError::Invalid(
            "loft_to_point: profile is empty".into(),
        ));
    }
    if !apex.is_finite() {
        return Err(GeometryError::Invalid(
            "loft_to_point: apex must be finite".into(),
        ));
    }
    let patch = Body::patch_profile(profile)?;
    let (normal, origin) = crate::direct_edit::face_outward_plane(&patch).ok_or_else(|| {
        GeometryError::Invalid("loft_to_point: profile does not fill a planar face".into())
    })?;
    let normal = normal.normalize_or_zero();
    if normal.length_squared() < 0.5 {
        return Err(GeometryError::Invalid(
            "loft_to_point: profile plane has no valid normal".into(),
        ));
    }
    let Some([mn, mx]) = patch.bounding_box() else {
        return Err(GeometryError::Invalid(
            "loft_to_point: profile has no bounds".into(),
        ));
    };
    let scale = (mx - mn).length().max(1.0);
    let height = (apex - origin).dot(normal);
    if !height.is_finite() || height.abs() <= 1.0e-7 * scale {
        return Err(GeometryError::Invalid(
            "loft_to_point: apex must lie off the profile plane".into(),
        ));
    }
    Ok(())
}

pub(crate) fn loft_to_point_occt(
    profile: &[ProfileSegment],
    apex: DVec3,
) -> Result<Body, GeometryError> {
    validate_profile_apex(profile, apex)?;
    if let [ProfileSegment::Arc {
        p0,
        p1,
        center,
        normal,
        x_dir,
        y_dir,
        radius,
        t0,
        t1,
        ..
    }] = profile
    {
        let tau = std::f64::consts::TAU;
        if p0.distance(*p1) <= 1.0e-7 * radius.max(1.0)
            && ((*t1 - *t0).abs() - tau).abs() <= 1.0e-6
        {
            let n = normal.normalize_or_zero();
            let h = (apex - *center).dot(n);
            let lateral = (apex - *center) - n * h;
            let scale = radius.max(h.abs()).max(1.0);
            if n.length_squared() > 0.5
                && h.abs() > 1.0e-9
                && lateral.length() <= 1.0e-6 * scale
            {
                let axis = if h > 0.0 { n } else { -n };
                let _ = (x_dir, y_dir);
                let ref_dir = if axis.cross(*x_dir).length_squared() > 1e-12 {
                    *x_dir
                } else {
                    *y_dir
                };
                let body = Body::cone(*center, axis, ref_dir, *radius, 0.0, h.abs())?;
                let volume = body.volume();
                if !volume.is_finite() || volume <= 0.0 {
                    return Err(GeometryError::Failed(format!(
                        "loft_to_point: the OCCT cone has invalid volume {volume}"
                    )));
                }
                return Ok(body);
            }
        }
    }
    let wire = crate::thrivima_bridge::wire_from_profile(profile)?;
    let builder = occt_topo::Builder;
    let apex_v = builder.make_vertex(
        &occt_gp::Pnt::new(apex.x, apex.y, apex.z),
        1.0e-7,
    );
    let mut ts = occt_brepfill::api::ThruSections::new(true, true, 1.0e-6);
    ts.add_wire(&wire);
    ts.add_vertex(&apex_v)
        .map_err(|e| GeometryError::Failed(format!("loft_to_point: {e}")))?;
    ts.build()
        .map_err(|e| GeometryError::Failed(format!("loft_to_point: {e}")))?;
    if !ts.is_done() {
        return Err(GeometryError::Failed(
            "loft_to_point: the OCCT loft did not build".into(),
        ));
    }
    let body = crate::occt_payload::body_from_thrivima(vec![ts.shape().clone()]);
    let volume = body.volume();
    if !volume.is_finite() || volume <= 0.0 {
        return Err(GeometryError::Failed(format!(
            "loft_to_point: the OCCT solid has invalid volume {volume}"
        )));
    }
    Ok(body)
}

#[cfg(feature = "kernel-solidcore")]
fn solidcore_curve(segment: &ProfileSegment) -> Result<solidcore_ops::sweep::Curve, GeometryError> {
    use solidcore_ops::sweep::Curve;
    Ok(match segment {
        ProfileSegment::Line { p0, p1 } => Curve::Line {
            start: [p0.x, p0.y, p0.z],
            end: [p1.x, p1.y, p1.z],
        },
        ProfileSegment::Arc {
            center,
            normal,
            x_dir,
            y_dir,
            radius,
            t0,
            t1,
            ..
        } => {
            let (normal, y_dir, t0, t1) = if *t1 < *t0 {
                (-*normal, -*y_dir, -*t0, -*t1)
            } else {
                (*normal, *y_dir, *t0, *t1)
            };
            let x = x_dir.normalize_or_zero();
            let y = y_dir.normalize_or_zero();
            if x.length_squared() < 0.5 || y.length_squared() < 0.5 {
                return Err(GeometryError::Invalid(
                    "loft_to_point: arc has a degenerate frame".into(),
                ));
            }
            if t1 <= t0 + 1e-12 {
                return Err(GeometryError::Invalid(
                    "loft_to_point: arc has a zero angle".into(),
                ));
            }
            if normal.dot(x.cross(y)) < 0.0 {
                return Err(GeometryError::Invalid(
                    "loft_to_point: arc has a left-handed frame".into(),
                ));
            }
            let (s0, c0) = t0.sin_cos();
            let reference = (c0 * x + s0 * y).normalize_or_zero();
            if reference.length_squared() < 0.5 {
                return Err(GeometryError::Invalid(
                    "loft_to_point: arc reference is degenerate".into(),
                ));
            }
            let axis = normal.normalize_or_zero();
            Curve::Arc {
                center: [center.x, center.y, center.z],
                axis: [axis.x, axis.y, axis.z],
                reference: [reference.x, reference.y, reference.z],
                radius: *radius,
                start: 0.0,
                end: t1 - t0,
            }
        }
        ProfileSegment::Spline { curve } => {
            if curve.is_periodic {
                return Err(GeometryError::Invalid(
                    "loft_to_point: periodic spline profile segments are not supported".into(),
                ));
            }
            let points = curve
                .control_points
                .iter()
                .zip(&curve.weights)
                .map(|(p, &w)| [p.x, p.y, p.z, w])
                .collect();
            Curve::Nurbs {
                degree: curve.degree,
                points,
                knots: curve.knots.clone(),
            }
        }
    })
}

#[cfg(feature = "kernel-solidcore")]
fn loft_to_point_solidcore_impl(
    profile: &[ProfileSegment],
    apex: DVec3,
    tangent: bool,
) -> Result<Body, GeometryError> {
    use solidcore_convert::brep as sc_convert_brep;
    validate_profile_apex(profile, apex)?;
    let section: Vec<solidcore_ops::sweep::Curve> = profile
        .iter()
        .map(solidcore_curve)
        .collect::<Result<Vec<_>, _>>()?;
    let body = if tangent {
        solidcore_ops::sweep::loft_to_point_tangent(&section, [apex.x, apex.y, apex.z])
    } else {
        solidcore_ops::sweep::loft_to_point(&section, [apex.x, apex.y, apex.z])
    }
    .map_err(|e| GeometryError::Failed(format!("loft_to_point: {e}")))?;
    let (record, _order) = body
        .to_record()
        .map_err(|e| GeometryError::Failed(format!("loft_to_point: record: {e}")))?;
    let mut k = crate::solidcore::kernel();
    let rebuilt = sc_convert_brep::to_kernel_body(&mut k, &record, false)
        .map_err(|e| GeometryError::Failed(format!("loft_to_point: rebuild: {e}")))?;
    let out = crate::solidcore::from_brep(rebuilt);
    let volume = out.volume();
    if !volume.is_finite() || volume <= 0.0 {
        return Err(GeometryError::Failed(format!(
            "loft_to_point: the solidcore solid has invalid volume {volume}"
        )));
    }
    Ok(out)
}

#[cfg(feature = "kernel-solidcore")]
pub(crate) fn loft_to_point_solidcore(
    profile: &[ProfileSegment],
    apex: DVec3,
) -> Result<Body, GeometryError> {
    loft_to_point_solidcore_impl(profile, apex, false)
}

#[cfg(feature = "kernel-solidcore")]
pub(crate) fn loft_to_point_tangent_solidcore(
    profile: &[ProfileSegment],
    apex: DVec3,
) -> Result<Body, GeometryError> {
    loft_to_point_solidcore_impl(profile, apex, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect_profile() -> Vec<ProfileSegment> {
        let pts = [
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(10.0, 0.0, 0.0),
            DVec3::new(10.0, 10.0, 0.0),
            DVec3::new(0.0, 10.0, 0.0),
        ];
        (0..4)
            .map(|i| ProfileSegment::Line {
                p0: pts[i],
                p1: pts[(i + 1) % 4],
            })
            .collect()
    }

    fn circle_profile() -> Vec<ProfileSegment> {
        let r = 5.0;
        let tau = std::f64::consts::TAU;
        let p = DVec3::new(r, 0.0, 0.0);
        vec![ProfileSegment::Arc {
            p0: p,
            p1: p,
            center: DVec3::ZERO,
            normal: DVec3::Z,
            x_dir: DVec3::X,
            y_dir: DVec3::Y,
            radius: r,
            t0: 0.0,
            t1: tau,
        }]
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn loft_to_point_forms_the_pyramid_on_both_backends() {
        for (solidcore, backend) in [(false, "occt"), (true, "solidcore")] {
            let apex = DVec3::new(5.0, 5.0, 5.0);
            let body = if solidcore {
                loft_to_point_solidcore(&rect_profile(), apex)
            } else {
                loft_to_point_occt(&rect_profile(), apex)
            }
            .unwrap_or_else(|e| panic!("{backend}: pyramid loft failed: {e}"));
            assert_eq!(body.nb_solids(), 1, "{backend}: pyramid solid");
            let want = 100.0 * 5.0 / 3.0;
            assert!(
                (body.volume() - want).abs() < 1e-4 * want,
                "{backend}: pyramid volume {} vs {want}",
                body.volume()
            );
            let [mn, mx] = body.bounding_box().expect("bbox");
            assert!(
                mn.distance(DVec3::ZERO) < 1e-3
                    && (mx.x - 10.0).abs() < 1e-3
                    && (mx.y - 10.0).abs() < 1e-3
                    && (mx.z - 5.0).abs() < 1e-3,
                "{backend}: pyramid bbox {mn:?}..{mx:?}"
            );
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn loft_to_point_forms_the_cone_on_both_backends() {
        let pi = std::f64::consts::PI;
        for (solidcore, backend) in [(false, "occt"), (true, "solidcore")] {
            let apex = DVec3::new(0.0, 0.0, 6.0);
            let body = if solidcore {
                loft_to_point_solidcore(&circle_profile(), apex)
            } else {
                loft_to_point_occt(&circle_profile(), apex)
            }
            .unwrap_or_else(|e| panic!("{backend}: cone loft failed: {e}"));
            assert_eq!(body.nb_solids(), 1, "{backend}: cone solid");
            let want = pi * 25.0 * 6.0 / 3.0;
            assert!(
                (body.volume() - want).abs() < 1e-4 * want,
                "{backend}: cone volume {} vs {want}",
                body.volume()
            );
        }
    }

    #[cfg(feature = "kernel-solidcore")]
    #[test]
    fn loft_to_point_refuses_coplanar_apex_and_empty_profile() {
        let coplanar = DVec3::new(5.0, 5.0, 0.0);
        for solidcore in [false, true] {
            let err = if solidcore {
                loft_to_point_solidcore(&rect_profile(), coplanar)
            } else {
                loft_to_point_occt(&rect_profile(), coplanar)
            }
            .expect_err("coplanar apex");
            assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
            let err = if solidcore {
                loft_to_point_solidcore(&[], DVec3::new(0.0, 0.0, 5.0))
            } else {
                loft_to_point_occt(&[], DVec3::new(0.0, 0.0, 5.0))
            }
            .expect_err("empty profile");
            assert!(matches!(err, GeometryError::Invalid(_)), "got {err:?}");
        }
    }
}
