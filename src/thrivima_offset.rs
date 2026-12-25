//! The Thrivima offset-faces lane (the `Body::offset_faces` /
//! `Body::offset_surface` OcctRust arm): each picked face is rebuilt on its
//! own with its surface moved along the outward normal (the composed face
//! orientation picks the sign) and its boundary edges lifted onto the new
//! surface through the face pcurves. The per-face rebuild yields fresh edge
//! TShapes (sharp edges come apart), and the faces are collected into a
//! standalone shell — promoted to a solid when the pick closes up.

use std::sync::Arc;

use occt_brepbuilder2::modifier::{Modification, Modifier, NewSurface};
use occt_geom::geom2d::{Curve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{GeomSurface, HCurve, HSurface, Surface};
use occt_gp::{Ax3, Pnt};
use occt_topo::brep::tool as bt;
use occt_topo::brep::Continuity;
use occt_topo::{Builder, Edge, Face, Location, Orientation, Shape, Vertex};

use occt_brepbuilder2::Result as B2Result;

/// The offset surface in the surface's own parameter frame: planes shift
/// their origin along the normal, the radial quadrics change their radius
/// (the parameterization — and so the pcurves — stay unchanged).
fn offset_surface_local(s: &Surface, off: f64) -> Option<Surface> {
    match s {
        Surface::Plane(pl) => {
            let a3 = pl.position();
            let d = a3.direction();
            let l = a3.location();
            let n = glam::DVec3::new(d.x(), d.y(), d.z());
            let o = glam::DVec3::new(l.x(), l.y(), l.z());
            let no = o + n * off;
            let vx = a3.x_direction();
            let new_a3 = Ax3::new(Pnt::new(no.x, no.y, no.z), *d, *vx).ok()?;
            Some(Surface::Plane(occt_geom::Plane::new(new_a3)))
        }
        Surface::Cylinder(cy) => {
            let r = cy.radius() + off;
            if r <= 0.0 {
                return None;
            }
            Some(Surface::Cylinder(
                occt_geom::CylindricalSurface::new(cy.position().clone(), r).ok()?,
            ))
        }
        Surface::Sphere(sp) => {
            let r = sp.radius() + off;
            if r <= 0.0 {
                return None;
            }
            Some(Surface::Sphere(
                occt_geom::SphericalSurface::new(sp.position().clone(), r).ok()?,
            ))
        }
        Surface::Torus(to) => {
            let mr = to.minor_radius() + off;
            if mr <= 0.0 {
                return None;
            }
            Some(Surface::Torus(
                occt_geom::ToroidalSurface::new(
                    to.position().clone(),
                    to.major_radius(),
                    mr,
                )
                .ok()?,
            ))
        }
        _ => None,
    }
}

/// One picked face's rebuild payload: the face TShape address, the root
/// face shape (for the pcurves), the new local surface, and the face's
/// combined location (the world placement of the local surface).
struct OffsetFaceMod {
    face_addr: usize,
    face: Face,
    new_surface: HSurface,
    loc: Location,
}

impl OffsetFaceMod {
    /// The lifted 3D curve of one edge: the pcurve on this face sampled and
    /// evaluated on the new surface (the same parameter values — the offset
    /// keeps the parameterization), interpolated back into a BSpline.
    fn lifted_curve(&self, e: &Edge) -> Option<HCurve> {
        let tol = bt::tolerance_edge(e);
        if bt::degenerated(e) {
            return None;
        }
        let (pcurve_opt, fp, lp, _) = bt::curve_on_surface(e, &self.face);
        let pcurve = pcurve_opt?;
        let adaptor = occt_geom::adaptor2d::Geom2dAdaptorCurve::new(&pcurve).ok()?;
        let n = 32usize;
        if (lp - fp).abs() < 1.0e-14 {
            return None;
        }
        let mut pts: Vec<Pnt> = Vec::with_capacity(n + 1);
        let mut params: Vec<f64> = Vec::with_capacity(n + 1);
        for k in 0..=n {
            let u = fp + (lp - fp) * (k as f64 / n as f64);
            let p2 = adaptor.d0(u).ok()?;
            let p3 = self.new_surface.value(p2.x(), p2.y()).ok()?;
            pts.push(p3);
            params.push(u);
        }
        let mut interp = occt_approx::interpolate::GeomApiInterpolate::with_parameters(
            &pts,
            &params,
            false,
            tol.max(1.0e-9),
        )
        .ok()?;
        interp.perform().ok()?;
        if !interp.is_done() {
            return None;
        }
        let bc = interp.curve().ok()?;
        Some(Arc::new(occt_geom::Curve::BSpline(bc)))
    }
}

impl Modification for OffsetFaceMod {
    fn new_surface(&self, f: &Face) -> B2Result<Option<NewSurface>> {
        if f.as_shape().tshape_addr() != self.face_addr {
            return Ok(None);
        }
        Ok(Some(NewSurface {
            surface: Some(self.new_surface.clone()),
            loc: self.loc.clone(),
            tol: bt::tolerance_face(f),
            rev_wires: false,
            rev_face: false,
        }))
    }

    fn new_curve(&self, e: &Edge) -> B2Result<Option<(Option<HCurve>, Location, f64)>> {
        let tol = bt::tolerance_edge(e);
        if bt::degenerated(e) {
            return Ok(Some((None, Location::default(), tol)));
        }
        Ok(Some((
            self.lifted_curve(e),
            self.loc.clone(),
            tol,
        )))
    }

    fn new_point(&self, _: &Vertex) -> B2Result<Option<(Pnt, f64)>> {
        Ok(None)
    }

    fn new_curve2d(
        &self,
        e: &Edge,
        f: &Face,
        _new_e: &Edge,
        _new_f: Option<&Face>,
    ) -> B2Result<Option<(Option<HCurve2d>, f64)>> {
        let tol = bt::tolerance_edge(e);
        let (base, fp, lp, _) = bt::curve_on_surface(e, f);
        let Some(base) = base else { return Ok(None) };
        let trimmed: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(
            base, fp, lp, true, true,
        )?));
        Ok(Some((Some(trimmed), tol)))
    }

    fn new_parameter(&self, _: &Vertex, _: &Edge) -> B2Result<Option<(f64, f64)>> {
        Ok(None)
    }

    fn continuity(
        &self,
        e: &Edge,
        f1: &Face,
        f2: &Face,
        _: &Edge,
        _: &Face,
        _: &Face,
    ) -> B2Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}

/// The `offset_faces` lane (called after the distance / face-count gates).
pub fn offset_faces(
    body: &crate::Body,
    slots: &[usize],
    distance: f64,
) -> crate::Result<crate::Body> {
    use crate::thrivima_bridge as tb;

    let occ = body
        .occurrences()
        .map_err(|e| crate::GeometryError::Failed(format!("offset_faces: {e}")))?;
    let roots = body.thrivima_roots();
    let face_count = occ.faces.len();
    let picked: Vec<usize> = if slots.is_empty() {
        (0..face_count).collect()
    } else {
        let mut out = Vec::new();
        for &slot in slots {
            if slot >= face_count {
                return Err(crate::GeometryError::Invalid(format!(
                    "offset_faces: face occurrence {slot} does not exist (the body has {face_count} faces)"
                )));
            }
            if !out.contains(&slot) {
                out.push(slot);
            }
        }
        out
    };
    if picked.is_empty() {
        return Err(crate::GeometryError::Invalid(
            "offset_faces: no faces picked".into(),
        ));
    }
    let signs = tb::thrivima_face_orientation_signs(&roots);
    let mut out_faces: Vec<Shape> = Vec::with_capacity(picked.len());
    let mut missing = 0usize;
    for &idx in &picked {
        let fo = occ.faces[idx];
        let Some((fs, _)) = tb::thrivima_nth_occurrence(&roots, fo.tshape_idx) else {
            missing += 1;
            continue;
        };
        let face = Face::from_shape_unchecked(fs.clone());
        let (s_opt, l) = bt::surface(&face);
        let Some(s) = s_opt else {
            missing += 1;
            continue;
        };
        let sign = signs.get(idx).copied().unwrap_or(1.0);
        let Some(new_s) = offset_surface_local(&s, sign * distance) else {
            missing += 1;
            continue;
        };
        let modifier = OffsetFaceMod {
            face_addr: fs.tshape_addr(),
            face: face.clone(),
            new_surface: Arc::new(new_s),
            loc: l,
        };
        let mut m = Modifier::new(&fs);
        m.perform(&modifier)
            .map_err(|e| crate::GeometryError::Failed(format!("offset_faces: {e}")))?;
        if !m.is_done() {
            return Err(crate::GeometryError::Failed(
                "offset_faces: the modifier did not converge".into(),
            ));
        }
        let modified = m
            .modified_shape(&fs)
            .map_err(|e| crate::GeometryError::Failed(format!("offset_faces: {e}")))?
            .clone();
        let orient = if sign < 0.0 {
            Orientation::Reversed
        } else {
            Orientation::Forward
        };
        out_faces.push(modified.oriented(orient));
    }
    if missing > 0 {
        return Err(crate::GeometryError::Failed(format!(
            "offset_faces could not apply to {missing} face(s) carrying no surface"
        )));
    }
    if out_faces.is_empty() {
        return Err(crate::GeometryError::Failed(
            "offset_faces produced a body with no faces".into(),
        ));
    }
    let builder = Builder;
    let shell = builder.make_shell();
    for f in &out_faces {
        builder
            .add(shell.as_shape(), f)
            .map_err(|e| crate::GeometryError::Failed(format!("offset_faces: shell: {e}")))?;
    }
    let root_shape = if bt::is_closed(shell.as_shape()) {
        let solid = builder.make_solid();
        builder
            .add(solid.as_shape(), shell.as_shape())
            .map_err(|e| crate::GeometryError::Failed(format!("offset_faces: solid: {e}")))?;
        Shape::from(solid)
    } else {
        Shape::from(shell)
    };
    Ok(crate::occt_payload::body_from_thrivima(vec![root_shape]))
}
