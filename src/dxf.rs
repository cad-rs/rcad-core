//! The DXF v2 boundary-curve reads — the flat XY projection's native
//! entity forms. The v1 contract sampled every curved edge into polyline
//! segments; v2 answers a native ARC/CIRCLE for the analytic curves whose
//! located plane is parallel to the projection plane (a circle projects
//! to a circle only there — anywhere else the honest form is the sampled
//! polyline, the v1 fallback).

use crate::geom_value::CurveValue;

/// One boundary edge as the flat projection's curve form.
#[derive(Debug)]
pub enum BoundaryEdgeCurve {
    /// A straight edge: the projected endpoints.
    Line { p0: [f64; 2], p1: [f64; 2] },
    /// A circular arc on a Z-parallel plane: the projected center, radius
    /// and the start/end angles in degrees CCW from +X (the DXF ARC
    /// convention).
    Arc {
        center: [f64; 2],
        radius: f64,
        start_deg: f64,
        end_deg: f64,
    },
    /// A full circle on a Z-parallel plane.
    Circle {
        center: [f64; 2],
        radius: f64,
    },
    /// The sampled fallback for every other curve kind (the v1 form).
    Sampled { points: Vec<[f64; 2]> },
}

/// The plane-parallel tolerance: a curve's located plane answers the
/// native ARC/CIRCLE only when its normal is Z within this slack (a
/// circle on a tilted plane projects to an ellipse — never a native
/// entity).
pub const Z_PARALLEL: f64 = 1.0 - 1.0e-9;

/// The Thrivima wire's boundary edges as the flat projection's curve
/// forms: `wire_world` is the wire occurrence's world placement and each
/// edge's own location is composed on top of it. A line answers its
/// projected endpoints; a circle answers the native ARC/CIRCLE when its
/// world-placed plane is parallel to XY (the angles from the world-placed
/// x_dir, degrees CCW from +X; a closed circle answers the CIRCLE form);
/// every other curve kind answers its sampled polyline (the analytic
/// kinds through [`CurveValue::point_at`], the non-evaluatable free-form
/// kinds by their world-placed endpoints when the edge carries them).
pub fn thrivima_wire_boundary_edge_curves(
    wire: &occt_topo::Wire,
    wire_world: glam::DAffine3,
    samples_per_edge: usize,
) -> Vec<BoundaryEdgeCurve> {
    let n = samples_per_edge.max(1);
    let mut out = Vec::new();
    for e in crate::thrivima_bridge::shape_children(wire.as_shape()) {
        if e.shape_type() != occt_topo::ShapeEnum::Edge {
            continue;
        }
        let Some((curve, range)) = crate::thrivima_bridge::edge_curve_local(&e) else {
            continue;
        };
        // The edge's own location carries its frame into the wire's world.
        let world = crate::thrivima_bridge::compose_world(&wire_world, &e);
        match &curve {
            CurveValue::Line { origin, direction } => {
                let p0 = world.transform_point3(*origin + *direction * range[0]);
                let p1 = world.transform_point3(*origin + *direction * range[1]);
                out.push(BoundaryEdgeCurve::Line {
                    p0: [p0.x, p0.y],
                    p1: [p1.x, p1.y],
                });
            }
            CurveValue::Circle {
                center,
                normal,
                x_dir,
                radius,
            } => {
                let center = world.transform_point3(*center);
                let normal = world.transform_vector3(*normal).normalize_or_zero();
                let x_dir = world.transform_vector3(*x_dir).normalize_or_zero();
                let nz = normal.z;
                if nz.abs() > Z_PARALLEL {
                    // The parameter runs CCW around the normal from x_dir;
                    // a normal pointing down flips the sense in XY.
                    let phi = x_dir.y.atan2(x_dir.x).to_degrees();
                    let (a0, a1) = if nz >= 0.0 {
                        (phi + range[0].to_degrees(), phi + range[1].to_degrees())
                    } else {
                        (phi - range[1].to_degrees(), phi - range[0].to_degrees())
                    };
                    let closed = (range[1] - range[0]).abs()
                        >= std::f64::consts::TAU - 1.0e-9
                        || match (curve.point_at(range[0]), curve.point_at(range[1])) {
                            (Some(a), Some(b)) => {
                                let wa = world.transform_point3(a);
                                let wb = world.transform_point3(b);
                                wa.distance(wb) < 1.0e-9
                            }
                            _ => false,
                        };
                    if closed {
                        out.push(BoundaryEdgeCurve::Circle {
                            center: [center.x, center.y],
                            radius: *radius,
                        });
                    } else {
                        out.push(BoundaryEdgeCurve::Arc {
                            center: [center.x, center.y],
                            radius: *radius,
                            start_deg: a0.rem_euclid(360.0),
                            end_deg: a1.rem_euclid(360.0),
                        });
                    }
                } else {
                    push_sampled_curve(&mut out, &curve, &world, &e, range, n);
                }
            }
            _ => push_sampled_curve(&mut out, &curve, &world, &e, range, n),
        }
    }
    out
}

/// The sampled fallback arm: the analytic kinds sample through
/// [`CurveValue::point_at`] over the edge's range; the free-form kinds
/// (`point_at` is `None`) answer their world-placed vertex endpoints,
/// and are skipped when the edge carries no vertex pair.
fn push_sampled_curve(
    out: &mut Vec<BoundaryEdgeCurve>,
    curve: &CurveValue,
    world: &glam::DAffine3,
    edge: &occt_topo::Shape,
    range: [f64; 2],
    n: usize,
) {
    let (t0, t1) = (range[0], range[1]);
    if let Some(start) = curve.point_at(t0) {
        let located = |t: f64| {
            let p = curve.point_at(t).unwrap_or(start);
            let q = world.transform_point3(p);
            [q.x, q.y]
        };
        out.push(sampled_edge(&located, t0, t1, n));
        return;
    }
    let points: Vec<[f64; 2]> = crate::thrivima_bridge::shape_children(edge)
        .into_iter()
        .filter(|v| v.shape_type() == occt_topo::ShapeEnum::Vertex)
        .filter_map(|v| crate::thrivima_bridge::vertex_world_point(&v))
        .map(|p| {
            let q = world.transform_point3(p);
            [q.x, q.y]
        })
        .collect();
    if points.len() >= 2 {
        out.push(BoundaryEdgeCurve::Sampled { points });
    }
}

/// The per-edge sampled polyline (the v1 form): `n` segments between the
/// located endpoints, every point projected to XY.
fn sampled_edge(
    located: &impl Fn(f64) -> [f64; 2],
    t0: f64,
    t1: f64,
    n: usize,
) -> BoundaryEdgeCurve {
    let mut points = Vec::with_capacity(n + 1);
    for k in 0..=n {
        let frac = k as f64 / n as f64;
        points.push(located(t0 + (t1 - t0) * frac));
    }
    BoundaryEdgeCurve::Sampled { points }
}
