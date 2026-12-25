//! The Thrivima general-affine transform lane (the
//! `BRepBuilderAPI_GTransform` shape: `BRepBuilderAPI_NurbsConvert` then
//! the `GTrsfModification` pole walk).
//!
//! Thrivima's own `NurbsConvertModification` leaves the non-degenerated
//! pcurve branch unported (the `ProjLib_ComputeApprox` projection gap),
//! and the elementary-to-BSpline conversion preserves the surface
//! parameterization — so this module carries the pcurves through as they
//! are (the `Modifier` re-attaches the same 2D curves to the fresh faces)
//! and lets the `GTrsfModification` pass transform the poles.

use std::sync::Arc;

use occt_brepbuilder2::modifier::gtrsf::GTrsfModification;
use occt_brepbuilder2::modifier::{Modification, Modifier, NewSurface};
use occt_geom::geom2d::{Curve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{
    Curve, GeomCurve, GeomSurface, HCurve, HSurface, RectangularTrimmedSurface, Surface,
    TrimmedCurve,
};
use occt_gp::GTrsf;
use occt_topo::brep::tool as bt;
use occt_topo::brep::Continuity;
use occt_topo::{Edge, Face, Location, Shape, Vertex};

use occt_brepbuilder2::Result as B2Result;

fn change_bounds(knots: &[f64], a: f64, b: f64) -> Vec<f64> {
    let mut k = knots.to_vec();
    occt_bspl::bsplclib::reparametrize(a, b, &mut k);
    k
}

/// The NURBS conversion of the analytic geometry (the part of
/// `NurbsConvertModification` Thrivima ports) with the pcurves passed
/// through unchanged: the surface conversion reparametrizes the knots to
/// the old parameter range, so the existing 2D parameter curves stay
/// valid on the fresh faces.
struct NurbsKeepPcurves;

impl Modification for NurbsKeepPcurves {
    fn new_surface(&self, f: &Face) -> B2Result<Option<NewSurface>> {
        let (ss, l) = bt::surface(f);
        let Some(ss) = ss else { return Ok(None) };
        if matches!(ss.as_ref(), Surface::BSpline(_) | Surface::Bezier(_)) {
            return Ok(None);
        }
        let mut s: HSurface = ss.clone();
        let (curv_u1, curv_u2, curv_v1, curv_v2) = occt_bnd::brep_bnd_lib::uv_bounds(f)?;
        let tol = bt::tolerance_face(f);
        let tol_par = 0.1 * tol;
        let is_up = s.is_u_periodic();
        let is_vp = s.is_v_periodic();
        let (mut u1, mut u2, mut v1, mut v2) = (curv_u1, curv_u2, curv_v1, curv_v2);
        let (mut su1, mut su2, mut sv1, mut sv2) = s.bounds();
        if (u1 - su1).abs() <= tol_par {
            u1 = su1;
        }
        if (u2 - su2).abs() <= tol_par {
            u2 = su2;
        }
        if (v1 - sv1).abs() <= tol_par {
            v1 = sv1;
        }
        if (v2 - sv2).abs() <= tol_par {
            v2 = sv2;
        }
        if !is_up {
            u1 = su1.max(curv_u1);
            u2 = su2.min(curv_u2);
        }
        if !is_vp {
            v1 = sv1.max(curv_v1);
            v2 = sv2.min(curv_v2);
        }
        if is_up {
            let up = s.u_period()?;
            if u2 - u1 > up {
                u2 = u1 + up;
            }
        }
        if is_vp {
            let vp = s.v_period()?;
            if v2 - v1 > vp {
                v2 = v1 + vp;
            }
        }
        if (su1 - u1).abs() > tol
            || (su2 - u2).abs() > tol
            || (sv1 - v1).abs() > tol
            || (sv2 - v2).abs() > tol
        {
            s = Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new(
                s, u1, u2, v1, v2, true, true,
            )?));
        }
        let (su1, _su2, sv1, _sv2) = s.bounds();
        let mut bs = occt_convert::geom_convert::surface_to_bspline_surface(&s)?;
        let (utol, vtol) = bs.resolution(tol);
        if (curv_u1 - su1).abs() > utol && !bs.is_u_periodic() {
            let k = change_bounds(bs.u_knots(), u1, u2);
            bs.set_u_knots(1, &k)?;
        }
        if (curv_v1 - sv1).abs() > vtol && !bs.is_v_periodic() {
            let k = change_bounds(bs.v_knots(), v1, v2);
            bs.set_v_knots(1, &k)?;
        }
        let ns: HSurface = Arc::new(Surface::BSpline(bs));
        Ok(Some(NewSurface {
            surface: Some(ns),
            loc: l,
            tol,
            rev_wires: false,
            rev_face: false,
        }))
    }

    fn new_curve(&self, e: &Edge) -> B2Result<Option<(Option<HCurve>, Location, f64)>> {
        let tol = bt::tolerance_edge(e);
        if bt::degenerated(e) {
            return Ok(Some((None, Location::default(), tol)));
        }
        let (caux, l, f, la) = bt::curve(e);
        let Some(caux) = caux else { return Ok(None) };
        if matches!(caux.as_ref(), Curve::BSpline(_) | Curve::Bezier(_)) {
            return Ok(None);
        }
        let mut c: HCurve = caux.clone();
        let tol_par = tol * 0.1;
        let keep_whole = if c.is_periodic() {
            let p = c.period()?;
            let d = (la - f).abs();
            (d - p).abs() <= tol_par && la <= p
        } else {
            false
        };
        if !keep_whole {
            c = Arc::new(Curve::Trimmed(TrimmedCurve::new(c, f, la, true, true)?));
        }
        let mut bc = occt_convert::geom_convert::curve_to_bspline_curve(
            &c,
            occt_convert::ParameterisationType::TgtThetaOver2,
        )?;
        let (fnew, lnew) = (bc.first_parameter(), bc.last_parameter());
        if !bc.is_periodic() {
            let utol = bc.resolution(tol);
            if (f - fnew).abs() > utol || (la - lnew).abs() > utol {
                let k = change_bounds(bc.knots(), f, la);
                bc.set_knots(&k)?;
            }
        }
        let nc: HCurve = Arc::new(Curve::BSpline(bc));
        Ok(Some((Some(nc), l, tol)))
    }

    fn new_point(&self, _: &Vertex) -> B2Result<Option<(occt_gp::Pnt, f64)>> {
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

    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> B2Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}

/// The general affine map over the payload roots (the
/// `BRepBuilderAPI_GTransform` lane): the analytic geometry converts to
/// BSpline keeping its parameterization (pcurves carried through), then
/// the `GTrsfModification` transforms the poles.
pub fn affine_transform(roots: &[Shape], g: &GTrsf) -> crate::Result<Vec<Shape>> {
    let mut out = Vec::with_capacity(roots.len());
    for root in roots {
        let mid = {
            let mut m = Modifier::new(root);
            m.perform(&NurbsKeepPcurves)
                .map_err(|e| crate::GeometryError::Failed(format!("scale: nurbs convert: {e}")))?;
            if !m.is_done() {
                return Err(crate::GeometryError::Failed(
                    "scale: the nurbs conversion did not converge".into(),
                ));
            }
            m.modified_shape(root)
                .map_err(|e| crate::GeometryError::Failed(format!("scale: nurbs convert: {e}")))?
                .clone()
        };
        let mut m2 = Modifier::new(&mid);
        m2.perform(&GTrsfModification::new(g))
            .map_err(|e| crate::GeometryError::Failed(format!("scale: {e}")))?;
        if !m2.is_done() {
            return Err(crate::GeometryError::Failed(
                "scale: the affine transform did not converge".into(),
            ));
        }
        out.push(
            m2.modified_shape(&mid)
                .map_err(|e| crate::GeometryError::Failed(format!("scale: {e}")))?
                .clone(),
        );
    }
    Ok(out)
}
