//! The smooth loft, by SolidCraft's kernel boundary: it pairs the sections' curves and holes by
//! where they are, wherever each loop starts, and skins them in one call.

use brep_protocol::{Refusal, model, profile};
use solidcore::{Brep, Kernel};
use solidcore_record::{
    Loop2, MAX_BEZIER_CTRL, MAX_BEZIER_DEGREE, Plane, Region2, Seg2, Vec2, Vec3,
};

use crate::record::{boundary_err, brep_of};

/// The solid through `profiles[k]` in the xy plane moved `heights[k]` up z.
pub fn through(
    k: &mut Kernel,
    profiles: &[profile::Profile],
    heights: &[f64],
) -> Result<Brep, Refusal> {
    let mut joins = Vec::new();
    let mut sections = Vec::with_capacity(profiles.len());
    for (p, &h) in profiles.iter().zip(heights) {
        // The outline is the loop that runs counter-clockwise, wherever the section lists it.
        // It goes first, as `joins` lists the outline's curves before the holes'.
        let ccw = |lp: &Vec<profile::Seg>| {
            let alone = profile::Profile {
                loops: vec![lp.clone()],
            };
            alone.area() > 0.0
        };
        let first = p.loops.iter().position(ccw).unwrap_or(0);
        let mut order: Vec<usize> = (0..p.loops.len()).collect();
        order.sort_by_key(|&i| i != first);
        let mut loops = order
            .into_iter()
            .map(|i| outline(&p.loops[i], &mut joins))
            .collect::<Result<Vec<_>, _>>()?
            .into_iter();
        let outer = loops
            .next()
            .ok_or_else(|| Refusal::invalid("a section of no loops"))?;
        let plane = Plane {
            origin: Vec3::new(0.0, 0.0, h),
            x: Vec3::new(1.0, 0.0, 0.0),
            y: Vec3::new(0.0, 1.0, 0.0),
        };
        sections.push((
            plane,
            Region2 {
                outer,
                holes: loops.collect(),
            },
        ));
    }
    let shape = solidcraft_kernel::LoftShape::default();
    let body =
        solidcraft_kernel::loft_regions_shaped(&sections, &joins, &shape).map_err(boundary_err)?;
    let record = solidcraft_kernel::brep_record(&body).map_err(boundary_err)?;
    brep_of(k, &record)
}

/// A loop as the boundary's segments. `joins` gains whether each goes on along the curve of the
/// one before it, as the Bézier pieces of one spline do.
fn outline(segs: &[profile::Seg], joins: &mut Vec<bool>) -> Result<Loop2, Refusal> {
    let v = |p: [f64; 2]| Vec2::new(p[0], p[1]);
    let mut out = Vec::new();
    for s in segs {
        match *s {
            profile::Seg::Line { a, b } => out.push(Seg2::Line { a: v(a), b: v(b) }),
            profile::Seg::Arc {
                center,
                radius,
                start,
                sweep,
            } => out.push(Seg2::Arc {
                center: v(center),
                radius,
                start,
                sweep,
            }),
            profile::Seg::Conic { a, apex, b, w } => out.push(Seg2::Conic {
                a: v(a),
                apex: v(apex),
                b: v(b),
                w,
            }),
            profile::Seg::Spline(ref sp) => {
                for (i, piece) in beziers(sp).iter().enumerate() {
                    out.push(bezier(piece)?);
                    joins.push(i > 0);
                }
                continue;
            }
            _ => {
                return Err(Refusal::unsupported(
                    "this kind of profile segment is not supported",
                ));
            }
        }
        joins.push(false);
    }
    Ok(Loop2 { segs: out })
}

/// A spline's Bézier pieces: each inner knot inserted until it is there `degree` times.
fn beziers(sp: &model::Spline) -> Vec<Vec<[f64; 2]>> {
    let p = sp.degree;
    let (mut ctrl, mut knots) = crate::clamped(sp);
    let mut inner = knots[p + 1..ctrl.len()].to_vec();
    inner.dedup();
    for t in inner {
        while knots.iter().filter(|&&x| x == t).count() < p {
            crate::insert_knot(p, &mut knots, &mut ctrl, t);
        }
    }
    ctrl.windows(p + 1).step_by(p).map(<[_]>::to_vec).collect()
}

fn bezier(p: &[[f64; 2]]) -> Result<Seg2, Refusal> {
    let v = |i: usize| Vec2::new(p[i][0], p[i][1]);
    Ok(match p.len() - 1 {
        1 => Seg2::Line { a: v(0), b: v(1) },
        2 => Seg2::Conic {
            a: v(0),
            apex: v(1),
            b: v(2),
            w: 1.0,
        },
        3 => Seg2::Cubic {
            p0: v(0),
            p1: v(1),
            p2: v(2),
            p3: v(3),
        },
        n if n <= MAX_BEZIER_DEGREE => {
            let mut all = [Vec2::new(0.0, 0.0); MAX_BEZIER_CTRL];
            for (i, q) in all.iter_mut().enumerate().take(n + 1) {
                *q = v(i);
            }
            Seg2::Bezier { n: n as u8, p: all }
        }
        _ => {
            return Err(Refusal::unsupported(
                "SolidCraft's loft takes splines up to degree nine",
            ));
        }
    })
}
