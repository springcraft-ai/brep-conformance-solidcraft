//! The screw, by SolidCraft's modelling layer.

use brep_protocol::{Refusal, profile};
use solidcore::{Brep, Kernel};
use solidcore_ops::sweep::{Curve, ScrewSweepOptions, ScrewWalls, screw_sweep_with};

use crate::record::{body_brep, ops_err};

/// How far a wall may stray from its screw surface, mm: the least the screw sweep takes.
pub const SCREW_TOLERANCE: f64 = 1e-6;

/// `profile` turned by `angle` about z while it rises `rise` a radian, its first coordinate out
/// from the axis and its second up it.
pub fn screw(
    k: &mut Kernel,
    profile: &profile::Profile,
    rise: f64,
    angle: f64,
) -> Result<Brep, Refusal> {
    let [outline] = profile.loops.as_slice() else {
        return Err(Refusal::unsupported(
            "SolidCraft's screw sweep takes a profile of one loop",
        ));
    };
    let curves = outline.iter().map(curve).collect::<Result<Vec<_>, _>>()?;
    let options = ScrewSweepOptions {
        law: None,
        tolerance: SCREW_TOLERANCE,
        walls: ScrewWalls::default(),
    };
    let turn = std::f64::consts::TAU;
    let (pitch, turns) = (rise * turn, angle / turn);
    let (origin, axis) = ([0.0; 3], [0.0, 0.0, 1.0]);
    let body = screw_sweep_with(&curves, origin, axis, pitch, turns, &options).map_err(ops_err)?;
    body_brep(k, &body)
}

/// A profile's segment in the half-plane of x and z.
fn curve(s: &profile::Seg) -> Result<Curve, Refusal> {
    let at = |p: [f64; 2]| [p[0], 0.0, p[1]];
    let weighted = |p: [f64; 2], w: f64| [p[0], 0.0, p[1], w];
    Ok(match *s {
        profile::Seg::Line { a, b } => Curve::Line {
            start: at(a),
            end: at(b),
        },
        profile::Seg::Arc {
            center,
            radius,
            start,
            sweep,
        } => {
            // Counter-clockwise from x toward z is a turn about −y; a clockwise arc runs the
            // other way about +y, so that each arc runs as the profile does.
            let (axis, start) = if sweep > 0.0 {
                ([0.0, -1.0, 0.0], start)
            } else {
                ([0.0, 1.0, 0.0], -start)
            };
            Curve::Arc {
                center: at(center),
                axis,
                reference: [1.0, 0.0, 0.0],
                radius,
                start,
                end: start + sweep.abs(),
            }
        }
        profile::Seg::Spline(ref sp) => {
            let (ctrl, knots) = crate::clamped(sp);
            Curve::Nurbs {
                degree: sp.degree,
                points: ctrl.iter().map(|&p| weighted(p, 1.0)).collect(),
                knots,
            }
        }
        profile::Seg::Conic { a, apex, b, w } => Curve::Nurbs {
            degree: 2,
            points: vec![weighted(a, 1.0), weighted(apex, w), weighted(b, 1.0)],
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        },
        _ => {
            return Err(Refusal::unsupported(
                "this kind of profile segment is not supported",
            ));
        }
    })
}
