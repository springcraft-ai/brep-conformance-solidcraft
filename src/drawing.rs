//! Hidden-line drawings by SolidCraft's modelling layer. It draws exact lines and curves; the
//! kernel's own curve tessellator samples each at the chord height asked for.

use brep_protocol::{Projection, Refusal, model, view_axes};
use solidcore::{Brep, Kernel, Point3};
use solidcore_ops::hlr::{HlrError, Options, Placement, View, Visibility, hidden_lines, prepare};
use solidcore_record::{Seg2, Vec2, Vec3};

use crate::record::record_of;
use crate::{err, nurbs};

fn hlr_err(e: HlrError) -> Refusal {
    match e {
        HlrError::Unsupported(_) => Refusal::unsupported(e.to_string()),
        HlrError::Invalid(_) => Refusal::invalid(e.to_string()),
        _ => Refusal::failed(e.to_string()),
    }
}

fn vec(a: model::Vec3) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

/// `b` seen looking along `direction`. The conversion adds trims to `b`, so `b` is a build of
/// its own.
pub fn project(
    k: &mut Kernel,
    b: &mut Brep,
    direction: model::Vec3,
    tolerance: f64,
) -> Result<Projection, Refusal> {
    let (record, _) = record_of(k, b)?;
    // An edge between tangent faces is not drawn, and every kind of face is.
    let options = Options {
        tangent_edges: false,
        freeform: true,
        ..Options::default()
    };
    let length = direction.iter().map(|x| x * x).sum::<f64>().sqrt();
    let (across, up) = view_axes(direction);
    let view = View {
        x: vec(across),
        y: vec(up),
        d: vec(direction.map(|x| x / length)),
    };
    let still = Placement {
        body: 0,
        rotation: [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ],
        translation: Vec3::new(0.0, 0.0, 0.0),
    };
    let prepared = prepare(&record, &options).map_err(hlr_err)?;
    let drawing =
        hidden_lines(&[prepared], &[still], &view, &options, &|| false).map_err(hlr_err)?;
    if let Some(f) = drawing.unsupported.first() {
        return Err(Refusal::unsupported(format!(
            "the drawing leaves out face {}: {}",
            f.face, f.reason
        )));
    }
    let (mut visible, mut hidden) = (Vec::new(), Vec::new());
    for piece in drawing.lines.iter().flat_map(|l| &l.pieces) {
        // The kernel draws a covered piece by the piece it lies on.
        if piece.covered {
            continue;
        }
        let to = match piece.visibility {
            Visibility::Visible => &mut visible,
            Visibility::Hidden => &mut hidden,
            Visibility::Uncertain => {
                return Err(Refusal::failed(
                    "the drawing leaves undecided whether a line is seen",
                ));
            }
        };
        for s in &piece.geometry {
            to.push(sampled(k, s, tolerance)?);
        }
    }
    Ok(Projection::new(visible, hidden))
}

/// A drawn segment as a polyline, each chord within `tolerance` of it.
fn sampled(k: &Kernel, s: &Seg2, tolerance: f64) -> Result<Vec<[f64; 2]>, Refusal> {
    let at = |p: Vec2| Point3::new(p.x, p.y, 0.0);
    let bezier = |p: &[Vec2], w: Option<&[f64]>| {
        let points: Vec<Point3> = p.iter().map(|&q| at(q)).collect();
        let knots: Vec<f64> = std::iter::repeat_n(0.0, p.len())
            .chain(std::iter::repeat_n(1.0, p.len()))
            .collect();
        nurbs(&points, &knots, w, p.len() - 1)
    };
    let curve = match s {
        Seg2::Line { a, b } => return Ok(vec![[a.x, a.y], [b.x, b.y]]),
        Seg2::Arc {
            center,
            radius,
            start,
            sweep,
        } => {
            if sweep.abs() == std::f64::consts::TAU {
                crate::circle(k, at(*center), *radius)?
            } else {
                crate::arc(at(*center), *radius, *start, *sweep)?
            }
        }
        Seg2::Cubic { p0, p1, p2, p3 } => bezier(&[*p0, *p1, *p2, *p3], None)?,
        Seg2::Conic { a, apex, b, w } => bezier(&[*a, *apex, *b], Some(&[1.0, *w, 1.0]))?,
        Seg2::Bezier { n, p } => bezier(&p[..=usize::from(*n)], None)?,
    };
    // Only chord height is requested; zero disables angle and length limits.
    let samples = curve
        .tessellate_by_bisection(k, &curve.natural_interval(), tolerance, 0., 0.)
        .map_err(err)?;
    Ok(samples.points.into_iter().map(|p| [p.x, p.y]).collect())
}
