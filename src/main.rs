//! The SolidCraft adapter: answers the B-rep protocol's requests on stdin and stdout with the
//! solidcore kernel SolidCraft ships, so the conformance suite can drive that kernel.

mod drawing;
mod edit;
mod exchange;
mod loft;
mod query;
mod record;
mod sweeps;
mod tess;

use std::cell::RefCell;
use std::process::ExitCode;
use std::rc::Rc;

use brep_protocol::{Op, Refusal, model, model::Primitive, profile};
use solidcore::EntityRef;
use solidcore::blend::fillet_executive::api::{
    fillet_edges, fillet_edges_per_edge, variable_radius_fillet,
};
use solidcore::blend::fillet_solver::p1::FilletSurfaceGeneratorType;
use solidcore::boolean::api_brep::{boolean_difference, boolean_intersection, boolean_union};
use solidcore::curve::curve::Curve;
use solidcore::geom::attribute::{AttributeStore, ObjectKey};
use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::intersect::point_class::PointClassType;
use solidcore::mass::integrator::properties::{
    EstimatedMassProperties, MassPropertyRequest, MomentsAbout, PropertyAttributes, brep_area,
    brep_mass_properties_estimated, brep_volume,
};
use solidcore::nurbs::b_spline_curve::BSplineCurveForm;
use solidcore::primitive::api_curves::{CanonicalCurveParams, create_canonical_curve};
use solidcore::primitive::api_curves::{create_analytic_circle, create_arc, create_line_segment};
use solidcore::primitive::api_primitives as api;
use solidcore::primitive::primitive_creation::SweepOptions;
use solidcore::query::api_queries::brep_bounding_box;
use solidcore::query::api_queries::{edge_closest_point, edge_parameter_range};
use solidcore::query::api_queries::{faces_closest_distances_within, get_faces};
use solidcore::query::brep::BrepClassifier;
use solidcore::sweep::api_brep::create_curve_sweep;
use solidcore::sweep::api_brep::{create_linear_sweep, create_rotational_sweep};
use solidcore::sweep::api_surfaces::create_skin_primitive;
use solidcore::topology::brep::validation::{CheckLevel, check_brep};
use solidcore::{Brep, Point3, Vec3};
use solidcore::{EdgeId, FaceId};

/// https://github.com/tangency-labs/solidcraft/releases/tag/v0.78.0, the `solidcore` rev in Cargo.toml.
/// The solidcore crate's own version does not move with SolidCraft's releases, so this names them.
const VERSION: &str = "0.78.0";

/// Use the finest relative accuracy solidcore accepts for mass properties.
const ACCURACY: f64 = solidcore::mass::integrator::properties::ESTIMATE_ACCURACY_FINEST;

/// A point names an entity within ten times the suite's linear tolerance.
const PICK_DISTANCE: f64 = 10.0 * 1e-7;

struct Solidcore(solidcore::Kernel);

fn p3(a: model::Vec3) -> Point3 {
    Point3::new(a[0], a[1], a[2])
}

fn v3(a: model::Vec3) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn err(e: solidcore::SolidError) -> Refusal {
    use solidcore::error::ErrorKind;
    match e.kind() {
        ErrorKind::InvalidInput => Refusal::invalid(e.to_string()),
        ErrorKind::Unsupported | ErrorKind::Unported => Refusal::unsupported(e.to_string()),
        _ => Refusal::failed(e.to_string()),
    }
}

/// Moves a solid built about the world origin onto `frame`.
fn place(k: &mut solidcore::Kernel, mut b: Brep, f: &model::Frame) -> Result<Brep, Refusal> {
    let z = v3(f.x).cross(v3(f.y));
    if z.dot(v3(f.z)) < 0.0 {
        return Err("a left-handed frame".into());
    }
    let placement = Axis2Placement::new(p3(f.origin), v3(f.x), v3(f.y));
    solidcore::topology::brep::p5::transform(k, &mut b, &placement, None, false).map_err(err)?;
    Ok(b)
}

fn is_empty(b: &Brep) -> bool {
    b.face_list().is_empty()
}

/// How a solid was made, so each boolean can rebuild its operands: a boolean consumes them, and
/// `Brep::clone` keeps the original's geometry owners, which the checker rejects in the copy and in
/// anything built from it.
enum Recipe {
    Make(Primitive),
    Boolean(Op, Rc<Recipe>, Rc<Recipe>),
    /// Moved by the rows `[M | t]`, `M` a rotation or mirror times a scale.
    Move([[f64; 4]; 3], Rc<Recipe>),
    /// Edges named by points rounded each by its own radius.
    Blend {
        base: Rc<Recipe>,
        edges: Vec<model::Vec3>,
        sizes: Vec<f64>,
    },
    /// One edge rounded by a radius running evenly from `r_from` at its end nearest `from`.
    Variable {
        base: Rc<Recipe>,
        edge: model::Vec3,
        from: model::Vec3,
        r_from: f64,
        r_to: f64,
    },
    /// Grown by `distance` all round, convex edges rounded.
    Offset(Rc<Recipe>, f64),
    /// Hollowed to walls `thickness` thick, open through the faces the points lie on.
    Shell {
        base: Rc<Recipe>,
        open: Vec<model::Vec3>,
        thickness: f64,
    },
    /// The smooth solid through profile `k` in the frame's xy plane moved `heights[k]` up its z.
    LoftThrough {
        frame: model::Frame,
        profiles: Vec<profile::Profile>,
        heights: Vec<f64>,
    },
    /// Mapped by the rows `[M | t]`, `M` any invertible matrix.
    Affine([[f64; 4]; 3], Rc<Recipe>),
    /// The boolean of every solid in one call, a difference's target last.
    All(Op, Vec<Rc<Recipe>>),
    /// Edges named by points bevelled each by its own distance.
    Chamfer {
        base: Rc<Recipe>,
        edges: Vec<model::Vec3>,
        sizes: Vec<f64>,
    },
    /// One edge bevelled `d1` along the face `face` lies on and `d2` along the other.
    ChamferTwo {
        base: Rc<Recipe>,
        edge: model::Vec3,
        face: model::Vec3,
        d1: f64,
        d2: f64,
    },
    /// Edges rounded by `radius`, stopping `setback` short of the corners where three meet.
    Setback {
        base: Rc<Recipe>,
        edges: Vec<model::Vec3>,
        radius: f64,
        setback: f64,
    },
    /// Edges rounded curvature-continuously, the corners where three meet too, `setback` back.
    SetbackG2 {
        base: Rc<Recipe>,
        edges: Vec<model::Vec3>,
        radius: f64,
        setback: f64,
    },
    /// Faces moved `distance` along their outward normals.
    OffsetFaces {
        base: Rc<Recipe>,
        faces: Vec<model::Vec3>,
        distance: f64,
    },
    /// Faces tilted by `angle` about the plane through `origin` square to `pull`.
    Draft {
        base: Rc<Recipe>,
        faces: Vec<model::Vec3>,
        origin: model::Vec3,
        pull: model::Vec3,
        angle: f64,
    },
    /// Faces taken out, the hole closed by the surfaces round it.
    DeleteFaces {
        base: Rc<Recipe>,
        faces: Vec<model::Vec3>,
    },
    /// The face the point lies on moved rigidly by the rows `[R | t]`.
    MoveFace {
        base: Rc<Recipe>,
        face: model::Vec3,
        matrix: [[f64; 4]; 3],
    },
    /// One side of a split by the plane through `origin` square to `normal`: the side the normal
    /// points to when `front`.
    Split {
        base: Rc<Recipe>,
        origin: model::Vec3,
        normal: model::Vec3,
        front: bool,
    },
    /// The one solid of a STEP file.
    Step(Rc<str>),
}

struct Solid {
    recipe: Rc<Recipe>,
    brep: RefCell<Brep>,
}

fn build(k: &mut solidcore::Kernel, r: &Recipe) -> Result<Brep, Refusal> {
    match r {
        Recipe::Make(p) => make(k, p),
        Recipe::Boolean(op, a, b) => {
            let (a, b) = (build(k, a)?, build(k, b)?);
            match op {
                Op::Union => boolean_union(k, a, b),
                Op::Intersection => boolean_intersection(k, a, b),
                Op::Difference => boolean_difference(k, a, b),
            }
            .map_err(err)
        }
        Recipe::Move(m, base) => {
            let mut b = build(k, base)?;
            moved(k, &mut b, m)?;
            Ok(b)
        }
        Recipe::Blend { base, edges, sizes } => {
            let mut b = build(k, base)?;
            let ids = edges_at(k, &b, edges)?;
            if sizes.iter().all(|&x| x == sizes[0]) {
                // The kernel's tangent chain of the named edges, blended as it returns it.
                let ids = record::chain(k, &mut b, &ids)?;
                // Its section code for a round is 1.
                fillet_edges(k, &mut b, &ids, sizes[0], 1, 1, 1.0).map_err(err)?;
            } else {
                // The named edges alone: the chain does not say which named edge, and so which
                // radius, each of its edges continues.
                let kinds = vec![FilletSurfaceGeneratorType::Circular; ids.len()];
                fillet_edges_per_edge(k, &mut b, &ids, sizes, &kinds, 1, 1.0).map_err(err)?;
            }
            Ok(b)
        }
        Recipe::Variable {
            base,
            edge,
            from,
            r_from,
            r_to,
        } => {
            let mut b = build(k, base)?;
            let e = edges_at(k, &b, &[*edge])?[0];
            // Its law runs from the edge's start: which end is `from`.
            let mid = edge_parameter_range(&b, e).map_err(err)?.mid();
            let t = edge_closest_point(k, &b, e, v3(*from))
                .map_err(err)?
                .parameter;
            let (r0, r1) = if t <= mid {
                (*r_from, *r_to)
            } else {
                (*r_to, *r_from)
            };
            variable_radius_fillet(k, &mut b, &[e], r0, r1, 1, 1).map_err(err)?;
            Ok(b)
        }
        Recipe::Offset(base, distance) => {
            let b = build(k, base)?;
            edit::offset(k, b, *distance)
        }
        Recipe::Shell {
            base,
            open,
            thickness,
        } => {
            let b = build(k, base)?;
            edit::shell(k, b, open, *thickness)
        }
        Recipe::LoftThrough {
            frame,
            profiles,
            heights,
        } => {
            if profiles.len() < 2 || heights.windows(2).any(|w| w[1] <= w[0]) {
                return Err("a loft's heights must rise through two sections or more".into());
            }
            let b = loft::through(k, profiles, heights)?;
            place(k, b, frame)
        }
        Recipe::Affine(m, base) => {
            let mut b = build(k, base)?;
            edit::affine(k, &mut b, m)?;
            Ok(b)
        }
        Recipe::All(op, all) => {
            let breps = all
                .iter()
                .map(|r| build(k, r))
                .collect::<Result<Vec<_>, _>>()?;
            edit::merged(k, breps, *op)
        }
        Recipe::Chamfer { base, edges, sizes } => {
            let b = build(k, base)?;
            edit::chamfer(k, b, edges, sizes)
        }
        Recipe::ChamferTwo {
            base,
            edge,
            face,
            d1,
            d2,
        } => {
            let b = build(k, base)?;
            edit::chamfer_two(k, b, *edge, *face, *d1, *d2)
        }
        Recipe::Setback {
            base,
            edges,
            radius,
            setback,
        } => {
            let b = build(k, base)?;
            edit::fillet_setback(k, b, edges, *radius, *setback)
        }
        Recipe::SetbackG2 {
            base,
            edges,
            radius,
            setback,
        } => {
            let b = build(k, base)?;
            edit::fillet_setback_g2(k, b, edges, *radius, *setback)
        }
        Recipe::OffsetFaces {
            base,
            faces,
            distance,
        } => {
            let b = build(k, base)?;
            edit::offset_faces(k, b, faces, *distance)
        }
        Recipe::Draft {
            base,
            faces,
            origin,
            pull,
            angle,
        } => {
            let b = build(k, base)?;
            edit::draft(k, b, faces, *origin, *pull, *angle)
        }
        Recipe::DeleteFaces { base, faces } => {
            let mut b = build(k, base)?;
            edit::delete_faces(k, &mut b, faces)?;
            Ok(b)
        }
        Recipe::MoveFace { base, face, matrix } => {
            let b = build(k, base)?;
            edit::move_face(k, b, *face, matrix)
        }
        Recipe::Split {
            base,
            origin,
            normal,
            front,
        } => {
            let b = build(k, base)?;
            if is_empty(&b) {
                return Ok(b);
            }
            // The plane's tool reaches past the body wherever the plane meets it.
            let bounds = brep_bounding_box(k, &b, true).map_err(err)?;
            let (lo, hi) = (bounds.min(), bounds.max());
            let centre = (lo + hi) * 0.5;
            // The box fits in a ball of half its diagonal about the centre.
            let reach = (hi - lo).length() + (centre - p3(*origin)).length();
            edit::split(k, b, *origin, *normal, reach, *front)
        }
        Recipe::Step(text) => exchange::read_step(k, text),
    }
}

/// Ask for distance to each trimmed face, including its boundary. Never break a tie
/// at an edge or vertex by choosing the first face.
fn faces_at(
    k: &mut solidcore::Kernel,
    b: &mut Brep,
    points: &[model::Vec3],
) -> Result<Vec<FaceId>, Refusal> {
    use solidcore::topology::BrepId;

    if points.is_empty() {
        return Ok(Vec::new());
    }
    let id = BrepId::from_index(0);
    let faces = get_faces(b).map_err(err)?;
    let picks: Vec<_> = points.iter().copied().map(p3).collect();
    let distances =
        faces_closest_distances_within(k, b, id, &faces, &picks, PICK_DISTANCE).map_err(err)?;
    let mut found = Vec::with_capacity(points.len());
    for (i, p) in points.iter().enumerate() {
        let mut on = faces
            .iter()
            .zip(&distances)
            .filter(|(_, row)| row[i].is_some_and(|d| d <= PICK_DISTANCE));
        let Some((&face, _)) = on.next() else {
            return Err(Refusal::invalid(format!("no face passes through {p:?}")));
        };
        if on.next().is_some() {
            return Err(Refusal::unsupported(
                "a point on an edge or a vertex, where several faces meet",
            ));
        }
        found.push(face);
    }
    Ok(found)
}

/// The solid lofted through sections of matching curves, `degree` across them, capped.
fn skin(
    k: &mut solidcore::Kernel,
    sections: &[Vec<Curve>],
    degree: usize,
) -> Result<Brep, Refusal> {
    let counts: Vec<usize> = sections.iter().map(Vec::len).collect();
    if counts.iter().any(|&n| n != counts[0]) {
        return Err("sections of different curve counts".into());
    }
    let refs: Vec<Option<&Curve>> = sections.iter().flatten().map(Some).collect();
    Ok(create_skin_primitive(k, &counts, &refs, degree, true)
        .map_err(err)?
        .brep)
}

/// A spline's control points and knots with both ends clamped: its first and last parameters
/// inserted until each is a knot `degree` times, the same curve over the same parameters.
fn clamped(sp: &model::Spline) -> (Vec<[f64; 2]>, Vec<f64>) {
    let p = sp.degree;
    let (mut u, mut c) = (sp.knots.clone(), sp.ctrl.clone());
    let (a, b) = (sp.knots[p], sp.knots[sp.ctrl.len()]);
    for t in [a, b] {
        while u.iter().filter(|&&x| x == t).count() < p {
            insert_knot(p, &mut u, &mut c, t);
        }
    }
    let first = u.iter().rposition(|&x| x == a).unwrap_or(p) - p;
    let last = u.iter().position(|&x| x == b).unwrap_or(c.len()) - 1;
    let inner = u.iter().copied().filter(|&x| x > a && x < b);
    let knots = std::iter::repeat_n(a, p + 1)
        .chain(inner)
        .chain(std::iter::repeat_n(b, p + 1))
        .collect();
    (c[first..=last].to_vec(), knots)
}

/// Boehm's insertion of the knot `t`: one more control point, the curve unchanged.
fn insert_knot(p: usize, u: &mut Vec<f64>, c: &mut Vec<[f64; 2]>, t: f64) {
    let n = c.len();
    let mut k = p;
    while k + 1 < n && u[k + 1] <= t {
        k += 1;
    }
    let q = (0..=n)
        .map(|i| {
            if i + p <= k {
                c[i]
            } else if i > k {
                c[i - 1]
            } else {
                let a = (t - u[i]) / (u[i + p] - u[i]);
                [
                    (1.0 - a) * c[i - 1][0] + a * c[i][0],
                    (1.0 - a) * c[i - 1][1] + a * c[i][1],
                ]
            }
        })
        .collect();
    u.insert(k + 1, t);
    *c = q;
}

/// A clamped B-spline, or a rational one with `weights`, from its control points and its full
/// knot vector.
fn nurbs(
    points: &[Point3],
    knots: &[f64],
    weights: Option<&[f64]>,
    degree: usize,
) -> Result<Curve, Refusal> {
    let (mut unique, mut mults) = (Vec::new(), Vec::new());
    for &t in knots {
        if unique.last() == Some(&t) {
            *mults.last_mut().unwrap() += 1;
        } else {
            unique.push(t);
            mults.push(1);
        }
    }
    let curve = create_canonical_curve(&CanonicalCurveParams {
        points,
        knots: &unique,
        knot_multiplicities: &mults,
        weights,
        degree,
        form: BSplineCurveForm::Unspecified,
    })
    .map_err(err)?;
    Ok(Curve::from(curve))
}

/// A sweep's path from the origin along z, as one rational quadratic B-spline: each straight
/// piece a span of three points in line, each bend spans of a quarter turn or less, exact arcs.
fn path_curve(path: &[model::PathSeg]) -> Result<Curve, Refusal> {
    let (mut at, mut d, mut x) = (
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(1.0, 0.0, 0.0),
    );
    let (mut pts, mut ws) = (vec![at], vec![1.0]);
    let mut spans = 0usize;
    for seg in path {
        match *seg {
            model::PathSeg::Line { length } => {
                let end = at + d * length;
                pts.extend([at + d * (length / 2.0), end]);
                ws.extend([1.0, 1.0]);
                at = end;
                spans += 1;
            }
            model::PathSeg::Arc { radius, angle } => {
                let centre = at + x * radius;
                // The point `θ` round from the start, about the axis along y through `centre`.
                let out = |th: f64| (x * th.cos() - d * th.sin()) * -1.0;
                let n = (angle.abs() / std::f64::consts::FRAC_PI_2).ceil().max(1.0) as usize;
                let step = angle / n as f64;
                for i in 0..n {
                    let mid = step * (i as f64 + 0.5);
                    let w = (step / 2.0).cos();
                    let end = centre + out(step * (i as f64 + 1.0)) * radius;
                    pts.extend([centre + out(mid) * (radius / w), end]);
                    ws.extend([w, 1.0]);
                    spans += 1;
                }
                at = centre + out(angle) * radius;
                let (c, sn) = (angle.cos(), angle.sin());
                (d, x) = (d * c + x * sn, x * c - d * sn);
            }
        }
    }
    let knots: Vec<f64> = std::iter::repeat_n(0.0, 3)
        .chain((1..spans).flat_map(|i| [i as f64; 2]))
        .chain(std::iter::repeat_n(spans as f64, 3))
        .collect();
    nurbs(&pts, &knots, Some(&ws), 2)
}

/// The edge each point lies on: the nearest, which must pass within 1e-6 mm.
fn edges_at(
    k: &solidcore::Kernel,
    b: &Brep,
    points: &[model::Vec3],
) -> Result<Vec<EdgeId>, Refusal> {
    let all = solidcore::topology::brep::p1::edges(b, None).map_err(err)?;
    points
        .iter()
        .map(|&p| {
            all.iter()
                .filter_map(|&e| {
                    let c = edge_closest_point(k, b, e, v3(p)).ok()?;
                    Some((c.closest.distance, e))
                })
                .filter(|(d, _)| *d <= PICK_DISTANCE)
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, e)| e)
                .ok_or_else(|| Refusal::invalid(format!("no edge passes through {p:?}")))
        })
        .collect()
}

/// The protocol's similarity bound on MᵀM − c²I. A rigid move has c² = 1.
fn scaled_orthogonal(m: &[[f64; 4]; 3], c2: f64) -> bool {
    (0..3).all(|i| {
        (0..3).all(|j| {
            let dot = (0..3).map(|r| m[r][i] * m[r][j]).sum::<f64>();
            (dot - if i == j { c2 } else { 0.0 }).abs() <= 1e-8 * c2
        })
    })
}

/// `b` moved by the rows `[M | t]`, a rotation or mirror times a scale. solidcore's one transform
/// scales about the origin along its axes, then places, so a mirror is a rotation after a scale
/// of −1 along z. A stretch or a shear is not one transform, and is refused.
fn moved(k: &mut solidcore::Kernel, b: &mut Brep, m: &[[f64; 4]; 3]) -> Result<(), Refusal> {
    let col = |j: usize| Vec3::new(m[0][j], m[1][j], m[2][j]);
    let det = col(0).dot(col(1).cross(col(2)));
    if det == 0.0 || !det.is_finite() {
        return Err(Refusal::invalid("a degenerate motion"));
    }
    let c = det.abs().cbrt();
    if !scaled_orthogonal(m, c * c) {
        return Err(Refusal::unsupported(
            "a stretch or a shear is not one solidcore transform",
        ));
    }
    let flip = if det < 0.0 { -1.0 } else { 1.0 };
    // M = R·diag(c, c, flip·c), so R's columns are M's, the third flipped, over c.
    let (x, y) = (col(0) * (1.0 / c), col(1) * (1.0 / c));
    let placement = Axis2Placement::new(Point3::new(m[0][3], m[1][3], m[2][3]), x, y);
    solidcore::topology::brep::p5::transform(
        k,
        b,
        &placement,
        Some(Vec3::new(c, c, flip * c)),
        false,
    )
    .map_err(err)
}

/// The arc from the angle `start` by `sweep` about `c`, less than a whole circle.
fn arc(c: Point3, radius: f64, start: f64, sweep: f64) -> Result<Curve, Refusal> {
    let (a, b) = if sweep > 0.0 {
        (start, start + sweep)
    } else {
        (start + sweep, start)
    };
    // The kernel takes angles within a turn either way. An arc of more than a turn goes to it as
    // it is, to be refused.
    let turn = std::f64::consts::TAU;
    let back = if b - a > turn {
        0.0
    } else if b > turn {
        turn
    } else if a < -turn {
        -turn
    } else {
        0.0
    };
    let (a, b) = (a - back, b - back);
    let arc = create_arc(c, radius, a.to_degrees(), b.to_degrees()).map_err(err)?;
    Ok(Curve::from(arc))
}

/// The whole circle about `c`, analytic.
fn circle(k: &solidcore::Kernel, c: Point3, radius: f64) -> Result<Curve, Refusal> {
    Ok(Curve::from(
        create_analytic_circle(k, c, radius).map_err(err)?,
    ))
}

/// The suite's profile loops as solidcore curves in the plane `z` up the xy plane.
fn curves(p: &profile::Profile, z: f64) -> Result<Vec<Curve>, Refusal> {
    let mut out = Vec::new();
    for lp in &p.loops {
        for s in lp {
            match *s {
                profile::Seg::Line { a, b } => {
                    let line =
                        create_line_segment(Point3::new(a[0], a[1], z), Point3::new(b[0], b[1], z))
                            .map_err(err)?;
                    out.push(Curve::from(line));
                }
                profile::Seg::Arc {
                    center,
                    radius,
                    start,
                    sweep,
                } => {
                    let c = Point3::new(center[0], center[1], z);
                    if sweep.abs() == std::f64::consts::TAU {
                        return Err("a whole circle needs the kernel".into());
                    }
                    out.push(arc(c, radius, start, sweep)?);
                }
                profile::Seg::Spline(ref sp) => {
                    let (ctrl, knots) = clamped(sp);
                    let pts: Vec<Point3> =
                        ctrl.iter().map(|q| Point3::new(q[0], q[1], z)).collect();
                    out.push(nurbs(&pts, &knots, None, sp.degree)?);
                }
                profile::Seg::Conic { a, apex, b, w } => {
                    let pts: Vec<Point3> = [a, apex, b]
                        .iter()
                        .map(|q| Point3::new(q[0], q[1], z))
                        .collect();
                    let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
                    out.push(nurbs(&pts, &knots, Some(&[1.0, w, 1.0]), 2)?);
                }
                profile::Seg::Gn { .. } => {
                    return Err(Refusal::unsupported(
                        "a blend-section segment is not supported",
                    ));
                }
                // A kind of segment added to the protocol after this adapter was written.
                _ => {
                    return Err(Refusal::unsupported(
                        "this kind of profile segment is not supported",
                    ));
                }
            }
        }
    }
    Ok(out)
}

/// Whole circles, made by the kernel as analytic circles, in the plane `z` up the xy plane.
fn circles(k: &solidcore::Kernel, p: &profile::Profile, z: f64) -> Result<Vec<Curve>, Refusal> {
    let mut out = Vec::new();
    for lp in &p.loops {
        for s in lp {
            if let profile::Seg::Arc {
                center,
                radius,
                sweep,
                ..
            } = *s
                && sweep.abs() == std::f64::consts::TAU
            {
                let c = Point3::new(center[0], center[1], z);
                out.push(circle(k, c, radius)?);
            }
        }
    }
    Ok(out)
}

/// A profile's curves `z` up the xy plane: its whole circles as analytic circles, the rest as
/// segments.
fn profile_curves(
    k: &solidcore::Kernel,
    p: &profile::Profile,
    z: f64,
) -> Result<Vec<Curve>, Refusal> {
    let mut whole = circles(k, p, z)?;
    let rest = profile::Profile {
        loops: p
            .loops
            .iter()
            .map(|lp| {
                lp.iter()
                    .filter(|s| {
                        !matches!(s, profile::Seg::Arc { sweep, .. }
                            if sweep.abs() == std::f64::consts::TAU)
                    })
                    .cloned()
                    .collect()
            })
            .collect(),
    };
    whole.extend(curves(&rest, z)?);
    Ok(whole)
}

/// The profile carried from the origin along `path`, turning with it, its ends capped.
fn swept(
    k: &mut solidcore::Kernel,
    profile: &profile::Profile,
    path: &Curve,
) -> Result<Brep, Refusal> {
    let cs = profile_curves(k, profile, 0.0)?;
    let refs: Vec<Option<&Curve>> = cs.iter().map(Some).collect();
    let options = SweepOptions {
        cap_ends: true,
        profile_at_path_start: true,
        ..SweepOptions::default()
    };
    Ok(
        create_curve_sweep(k, &refs, Some(path), None, None, Some(&options))
            .map_err(err)?
            .brep,
    )
}

fn make(k: &mut solidcore::Kernel, p: &Primitive) -> Result<Brep, Refusal> {
    let o = Point3::new(0.0, 0.0, 0.0);
    let (b, frame) = match p {
        Primitive::Box { frame, size } => (api::create_box(k, o, size[0], size[1], size[2]), frame),
        Primitive::Cylinder {
            frame,
            radius,
            height,
        } => (api::create_cylinder(k, o, *radius, *height), frame),
        Primitive::Sphere { frame, radius } => (api::create_sphere(k, o, *radius), frame),
        Primitive::Torus {
            frame,
            major,
            minor,
        } => (api::create_torus(k, o, *major, *minor), frame),
        Primitive::Cone {
            frame,
            bottom,
            top,
            height,
        } => (api::create_cone(k, o, *bottom, *top, *height), frame),
        Primitive::Extrude {
            frame,
            profile,
            height,
        } => {
            let cs = profile_curves(k, profile, 0.0)?;
            let refs: Vec<Option<&Curve>> = cs.iter().map(Some).collect();
            let b = create_linear_sweep(k, &refs, Vec3::new(0.0, 0.0, 1.0), *height, true);
            (b, frame)
        }
        Primitive::Revolve {
            frame,
            profile,
            angle,
        } => {
            // Drawn with x out from the axis and y along it, turned about y; placed so that
            // local y is the frame's z and the turn runs from its x toward its y.
            let cs = profile_curves(k, profile, 0.0)?;
            let refs: Vec<Option<&Curve>> = cs.iter().map(Some).collect();
            let whole = *angle == std::f64::consts::TAU;
            let mut b = create_rotational_sweep(
                k,
                &refs,
                o,
                Vec3::new(0.0, 1.0, 0.0),
                angle.to_degrees(),
                !whole,
            )
            .map_err(err)?;
            let placement = Axis2Placement::new(p3(frame.origin), v3(frame.x), v3(frame.z));
            solidcore::topology::brep::p5::transform(k, &mut b, &placement, None, false)
                .map_err(err)?;
            return Ok(b);
        }
        Primitive::Loft {
            frame,
            profile,
            height,
            top,
            ..
        } => {
            let sections = [
                profile_curves(k, profile, 0.0)?,
                profile_curves(k, top, *height)?,
            ];
            let b = skin(k, &sections, 1)?;
            return place(k, b, frame);
        }
        Primitive::Sweep {
            frame,
            profile,
            path,
        } => {
            let b = swept(k, profile, &path_curve(path)?)?;
            return place(k, b, frame);
        }
        Primitive::SweepPath {
            frame,
            profile,
            path,
            twist,
        } => {
            if *twist != 0.0 {
                return Err(Refusal::unsupported(
                    "the curve sweep has no twist along the path",
                ));
            }
            let points: Vec<Point3> = path.ctrl.iter().map(|&p| p3(p)).collect();
            let b = swept(k, profile, &nurbs(&points, &path.knots, None, path.degree)?)?;
            return place(k, b, frame);
        }
        Primitive::Screw {
            frame,
            profile,
            rise,
            angle,
        } => {
            let b = sweeps::screw(k, profile, *rise, *angle)?;
            return place(k, b, frame);
        }
        _ => return Err(Refusal::unsupported("this constructor is not supported")),
    };
    place(k, b.map_err(err)?, frame)
}

impl Solidcore {
    fn solid(&mut self, recipe: Recipe) -> Result<Solid, Refusal> {
        let k = &mut self.0;
        let brep = build(k, &recipe)?;
        Ok(Solid {
            recipe: Rc::new(recipe),
            brep: RefCell::new(brep),
        })
    }

    /// A build of `s` of its own, for a call that changes the B-rep it reads.
    fn fresh(&mut self, s: &Solid) -> Result<Brep, Refusal> {
        build(&mut self.0, &s.recipe)
    }

    fn boolean_of(&mut self, op: Op, a: &Solid, b: &Solid) -> Result<Solid, Refusal> {
        self.solid(Recipe::Boolean(op, a.recipe.clone(), b.recipe.clone()))
    }

    fn blend(
        &mut self,
        s: &Solid,
        edges: &[model::Vec3],
        sizes: Vec<f64>,
    ) -> Result<Solid, Refusal> {
        if edges.is_empty() || sizes.len() != edges.len() {
            return Err("a blend names an edge and a size for each".into());
        }
        self.solid(Recipe::Blend {
            base: s.recipe.clone(),
            edges: edges.to_vec(),
            sizes,
        })
    }
}

/// The sum over `b`'s material regions, so lumps that touch along an edge or at a point measure
/// too, with the second moments about the centroid.
fn mass(k: &solidcore::Kernel, b: &mut Brep) -> Result<EstimatedMassProperties, Refusal> {
    let store = AttributeStore::new();
    let key_of = |_| ObjectKey(0);
    let attrs = PropertyAttributes {
        store: &store,
        key_of: &key_of,
    };
    let request = MassPropertyRequest {
        density: 1.0,
        moments_about: MomentsAbout::Centroid,
        manifold_solid_only: false,
        sheet_faces_area: false,
        area_centroid_without_material: false,
    };
    brep_mass_properties_estimated(k, b, ACCURACY, &request, &attrs).map_err(err)
}

impl brep_protocol::Kernel for Solidcore {
    type Solid = Solid;

    fn name(&self) -> String {
        "solidcraft".into()
    }

    fn version(&self) -> String {
        VERSION.into()
    }

    fn tolerance(&self) -> f64 {
        1e-5
    }

    fn configuration(&self) -> String {
        format!(
            "zone tolerance 1e-7 mm; bodies at default 1e-5 mm; integration accuracy {ACCURACY:e}; \
             screw walls within {:e} mm; hidden lines of freeform faces on",
            sweeps::SCREW_TOLERANCE
        )
    }

    fn make(&mut self, p: &Primitive) -> Result<Solid, Refusal> {
        self.solid(Recipe::Make(p.clone()))
    }

    fn union(&mut self, a: &Solid, b: &Solid) -> Result<Solid, Refusal> {
        self.boolean_of(Op::Union, a, b)
    }

    fn intersection(&mut self, a: &Solid, b: &Solid) -> Result<Solid, Refusal> {
        self.boolean_of(Op::Intersection, a, b)
    }

    fn difference(&mut self, a: &Solid, b: &Solid) -> Result<Solid, Refusal> {
        self.boolean_of(Op::Difference, a, b)
    }

    fn volume(&mut self, s: &Solid) -> Result<f64, Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok(0.0);
        }
        let k = &self.0;
        let store = AttributeStore::new();
        let key_of = |_| ObjectKey(0);
        let attrs = PropertyAttributes {
            store: &store,
            key_of: &key_of,
        };
        brep_volume(k, &mut s.brep.borrow_mut(), ACCURACY, &attrs).map_err(err)
    }

    fn area(&mut self, s: &Solid) -> Result<f64, Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok(0.0);
        }
        let k = &self.0;
        brep_area(k, &mut s.brep.borrow_mut(), ACCURACY).map_err(err)
    }

    fn centroid(&mut self, s: &Solid) -> Result<Option<model::Vec3>, Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok(None);
        }
        let k = &self.0;
        let c = mass(k, &mut s.brep.borrow_mut())?.centroid;
        Ok(Some([c.x, c.y, c.z]))
    }

    fn inertia(&mut self, s: &Solid) -> Result<[[f64; 3]; 3], Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok([[0.0; 3]; 3]);
        }
        let k = &self.0;
        Ok(mass(k, &mut s.brep.borrow_mut())?.inertia_tensor())
    }

    fn transform(&mut self, s: &Solid, matrix: [[f64; 4]; 3]) -> Result<Solid, Refusal> {
        self.solid(Recipe::Move(matrix, s.recipe.clone()))
    }

    fn fillet(&mut self, s: &Solid, edges: &[model::Vec3], radius: f64) -> Result<Solid, Refusal> {
        self.blend(s, edges, vec![radius; edges.len()])
    }

    fn fillet_radii(
        &mut self,
        s: &Solid,
        edges: &[model::Vec3],
        radii: &[f64],
    ) -> Result<Solid, Refusal> {
        self.blend(s, edges, radii.to_vec())
    }

    fn fillet_variable(
        &mut self,
        s: &Solid,
        edge: model::Vec3,
        from: model::Vec3,
        r_from: f64,
        r_to: f64,
    ) -> Result<Solid, Refusal> {
        self.solid(Recipe::Variable {
            base: s.recipe.clone(),
            edge,
            from,
            r_from,
            r_to,
        })
    }

    fn offset(&mut self, s: &Solid, distance: f64) -> Result<Solid, Refusal> {
        self.solid(Recipe::Offset(s.recipe.clone(), distance))
    }

    fn shell(&mut self, s: &Solid, open: &[model::Vec3], thickness: f64) -> Result<Solid, Refusal> {
        self.solid(Recipe::Shell {
            base: s.recipe.clone(),
            open: open.to_vec(),
            thickness,
        })
    }

    fn loft_through(
        &mut self,
        frame: &model::Frame,
        profiles: &[profile::Profile],
        heights: &[f64],
    ) -> Result<Solid, Refusal> {
        self.solid(Recipe::LoftThrough {
            frame: *frame,
            profiles: profiles.to_vec(),
            heights: heights.to_vec(),
        })
    }

    fn classify(&mut self, s: &Solid, points: &[model::Vec3]) -> Result<Vec<model::Side>, Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok(vec![model::Side::Out; points.len()]);
        }
        let k = &self.0;
        let b = s.brep.borrow();
        let mut c = BrepClassifier::of_brep(&b);
        points
            .iter()
            .map(|&p| {
                let pc = c.point_3d_classify(k, p3(p), 1e-7, true).map_err(err)?;
                // A point in a region is in when the region is material; any other class the
                // kernel gives is a place on the boundary: a face, an edge or a vertex.
                Ok(match (pc.point_class(), pc.object()) {
                    (PointClassType::Region, Some(EntityRef::Region(r))) => {
                        if c.brep().region(r).map_err(err)?.is_void == 0 {
                            model::Side::In
                        } else {
                            model::Side::Out
                        }
                    }
                    (PointClassType::Region, _) => model::Side::Out,
                    (PointClassType::Unknown, _) => {
                        return Err(Refusal::failed(format!(
                            "the classifier could not place {p:?}"
                        )));
                    }
                    _ => model::Side::On,
                })
            })
            .collect()
    }

    fn bounding_box(&mut self, s: &Solid) -> Result<[model::Vec3; 2], Refusal> {
        let k = &mut self.0;
        let b = brep_bounding_box(k, &s.brep.borrow(), true).map_err(err)?;
        let (lo, hi) = (b.min(), b.max());
        Ok([[lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]])
    }

    fn section(
        &mut self,
        s: &Solid,
        origin: model::Vec3,
        normal: model::Vec3,
        tolerance: f64,
    ) -> Result<Vec<Vec<model::Vec3>>, Refusal> {
        use solidcore::topology::brep::planar_section::{
            PlanarSectionOptions, SectionOutputs, create_planar_section_curves,
        };
        if tolerance <= 0.0 || !tolerance.is_finite() {
            return Err(Refusal::invalid("section tolerance must be positive"));
        }
        let k = &mut self.0;
        let opts = PlanarSectionOptions {
            outputs: SectionOutputs {
                curves_3d: true,
                ..Default::default()
            },
            ..Default::default()
        };
        let n = v3(normal) * (1.0 / v3(normal).length());
        let cut = create_planar_section_curves(k, &mut s.brep.borrow_mut(), p3(origin), n, &opts)
            .map_err(err)?;
        let mut pieces = Vec::new();
        for c in cut.curves_3d.unwrap_or_default() {
            // Only chord height is requested; zero disables angle and length limits.
            let samples = c
                .tessellate_by_bisection(k, &c.natural_interval(), tolerance, 0., 0.)
                .map_err(err)?;
            pieces.push(
                samples
                    .points
                    .into_iter()
                    .map(|p| [p.x, p.y, p.z])
                    .collect(),
            );
        }
        Ok(pieces)
    }

    fn check(&mut self, s: &Solid) -> Result<Vec<String>, Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok(Vec::new());
        }
        // The checker repairs what it checks (reversed curves, control nets that turn back), so
        // it runs on a fresh build and leaves the solid the other answers measure as it was.
        let k = &mut self.0;
        let mut fresh = build(k, &s.recipe)?;
        Ok(check_brep(k, &mut fresh, CheckLevel::Level2)
            .map_err(err)?
            .lines())
    }

    fn affine(&mut self, s: &Solid, matrix: [[f64; 4]; 3]) -> Result<Solid, Refusal> {
        let col = |j: usize| Vec3::new(matrix[0][j], matrix[1][j], matrix[2][j]);
        let det = col(0).dot(col(1).cross(col(2)));
        if !det.is_finite() || det == 0.0 {
            return Err(Refusal::invalid("a singular map"));
        }
        self.solid(Recipe::Affine(matrix, s.recipe.clone()))
    }

    fn union_all(&mut self, solids: &[&Solid]) -> Result<Solid, Refusal> {
        if solids.len() < 2 {
            return Err(Refusal::invalid("a union of many takes two solids or more"));
        }
        let all = solids.iter().map(|s| s.recipe.clone()).collect();
        self.solid(Recipe::All(Op::Union, all))
    }

    fn difference_all(&mut self, target: &Solid, tools: &[&Solid]) -> Result<Solid, Refusal> {
        if tools.is_empty() {
            return Err(Refusal::invalid(
                "a difference of many takes one tool or more",
            ));
        }
        let mut all: Vec<_> = tools.iter().map(|s| s.recipe.clone()).collect();
        all.push(target.recipe.clone());
        self.solid(Recipe::All(Op::Difference, all))
    }

    fn chamfer(
        &mut self,
        s: &Solid,
        edges: &[model::Vec3],
        distance: f64,
    ) -> Result<Solid, Refusal> {
        self.chamfer_distances(s, edges, &vec![distance; edges.len()])
    }

    fn chamfer_distances(
        &mut self,
        s: &Solid,
        edges: &[model::Vec3],
        distances: &[f64],
    ) -> Result<Solid, Refusal> {
        if edges.is_empty() || distances.len() != edges.len() {
            return Err(Refusal::invalid(
                "a chamfer names an edge and a distance for each",
            ));
        }
        self.solid(Recipe::Chamfer {
            base: s.recipe.clone(),
            edges: edges.to_vec(),
            sizes: distances.to_vec(),
        })
    }

    fn chamfer_two(
        &mut self,
        s: &Solid,
        edge: model::Vec3,
        face: model::Vec3,
        d1: f64,
        d2: f64,
    ) -> Result<Solid, Refusal> {
        self.solid(Recipe::ChamferTwo {
            base: s.recipe.clone(),
            edge,
            face,
            d1,
            d2,
        })
    }

    fn fillet_setback(
        &mut self,
        s: &Solid,
        edges: &[model::Vec3],
        radius: f64,
        setback: f64,
    ) -> Result<Solid, Refusal> {
        self.solid(Recipe::Setback {
            base: s.recipe.clone(),
            edges: edges.to_vec(),
            radius,
            setback,
        })
    }

    fn fillet_setback_g2(
        &mut self,
        s: &Solid,
        edges: &[model::Vec3],
        radius: f64,
        setback: f64,
    ) -> Result<Solid, Refusal> {
        self.solid(Recipe::SetbackG2 {
            base: s.recipe.clone(),
            edges: edges.to_vec(),
            radius,
            setback,
        })
    }

    fn offset_faces(
        &mut self,
        s: &Solid,
        faces: &[model::Vec3],
        distance: f64,
    ) -> Result<Solid, Refusal> {
        self.solid(Recipe::OffsetFaces {
            base: s.recipe.clone(),
            faces: faces.to_vec(),
            distance,
        })
    }

    fn draft(
        &mut self,
        s: &Solid,
        faces: &[model::Vec3],
        origin: model::Vec3,
        pull: model::Vec3,
        angle: f64,
    ) -> Result<Solid, Refusal> {
        self.solid(Recipe::Draft {
            base: s.recipe.clone(),
            faces: faces.to_vec(),
            origin,
            pull,
            angle,
        })
    }

    fn delete_faces(&mut self, s: &Solid, faces: &[model::Vec3]) -> Result<Solid, Refusal> {
        self.solid(Recipe::DeleteFaces {
            base: s.recipe.clone(),
            faces: faces.to_vec(),
        })
    }

    fn move_faces(
        &mut self,
        s: &Solid,
        faces: &[model::Vec3],
        matrix: [[f64; 4]; 3],
    ) -> Result<Solid, Refusal> {
        let [face] = faces else {
            if faces.is_empty() {
                return Err(Refusal::invalid("a face move names one face or more"));
            }
            return Err(Refusal::unsupported(
                "SolidCraft's face move takes one face; several are several calls",
            ));
        };
        self.solid(Recipe::MoveFace {
            base: s.recipe.clone(),
            face: *face,
            matrix,
        })
    }

    fn split(
        &mut self,
        s: &Solid,
        origin: model::Vec3,
        normal: model::Vec3,
    ) -> Result<(Solid, Solid), Refusal> {
        let n = v3(normal).length();
        if !n.is_finite() || n == 0.0 {
            return Err(Refusal::invalid("the plane's normal has no length"));
        }
        let side = |front| Recipe::Split {
            base: s.recipe.clone(),
            origin,
            normal,
            front,
        };
        Ok((self.solid(side(true))?, self.solid(side(false))?))
    }

    fn read_step(&mut self, text: &str) -> Result<Solid, Refusal> {
        self.solid(Recipe::Step(text.into()))
    }

    fn raycast(
        &mut self,
        s: &Solid,
        origin: model::Vec3,
        direction: model::Vec3,
    ) -> Result<Vec<f64>, Refusal> {
        Ok(self
            .raycasts(s, &[(origin, direction)])?
            .pop()
            .unwrap_or_default())
    }

    fn raycasts(
        &mut self,
        s: &Solid,
        rays: &[(model::Vec3, model::Vec3)],
    ) -> Result<Vec<Vec<f64>>, Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok(vec![Vec::new(); rays.len()]);
        }
        let b = self.fresh(s)?;
        query::raycasts(&mut self.0, b, rays)
    }

    fn project(
        &mut self,
        s: &Solid,
        direction: model::Vec3,
        tolerance: f64,
    ) -> Result<brep_protocol::Projection, Refusal> {
        if tolerance <= 0.0 || !tolerance.is_finite() {
            return Err(Refusal::invalid("the drawing's tolerance must be positive"));
        }
        if is_empty(&s.brep.borrow()) {
            return Ok(brep_protocol::Projection::default());
        }
        let mut b = self.fresh(s)?;
        drawing::project(&mut self.0, &mut b, direction, tolerance)
    }

    fn write_step(&mut self, s: &Solid) -> Result<String, Refusal> {
        let mut b = self.fresh(s)?;
        exchange::write_step(&mut self.0, &mut b)
    }

    fn mesh(&mut self, s: &Solid, tolerance: f64) -> Result<brep_protocol::Mesh, Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok(brep_protocol::Mesh::default());
        }
        let mut b = self.fresh(s)?;
        tess::mesh(&mut self.0, &mut b, tolerance)
    }

    fn display(&mut self, s: &Solid, tolerance: f64) -> Result<brep_protocol::Display, Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok(brep_protocol::Display::default());
        }
        let mut b = self.fresh(s)?;
        tess::display(&mut self.0, &mut b, tolerance)
    }

    fn curvature(
        &mut self,
        s: &Solid,
        points: &[model::Vec3],
    ) -> Result<Vec<Option<[f64; 2]>>, Refusal> {
        if is_empty(&s.brep.borrow()) {
            return Ok(vec![None; points.len()]);
        }
        let mut b = self.fresh(s)?;
        query::curvatures(&mut self.0, &mut b, points)
    }

    fn distance(&mut self, a: &Solid, b: &Solid) -> Result<f64, Refusal> {
        if is_empty(&a.brep.borrow()) || is_empty(&b.brep.borrow()) {
            return Err(Refusal::invalid("a distance takes two non-empty solids"));
        }
        let (a, b) = (self.fresh(a)?, self.fresh(b)?);
        query::distance(&mut self.0, a, b)
    }

    // The functions of the protocol that SolidCraft has one call for, in solidcore, its modelling
    // layer (solidcore-ops), its mesher (solidcore-tess), its STEP crates or its kernel boundary
    // (solidcraft-kernel). The others are left out, so that what is scored is SolidCraft:
    //
    // - None of those crates has a call for them: fillet_conic (its conic takes no shoulder),
    //   fillet_faces, full_round, interference, betti, section_area and slab.
    // - Its call answers another question than the protocol's:
    //   - move_faces of several faces: its face move takes one face; one face is supported.
    //   - sweep_path with a twist: the curve sweep called here has none; without one it is
    //     supported.
    //   - fillet_g2: its section takes a thumbweight, not the radius at its middle; one follows
    //     from the other only through the angle between the faces.
    //   - thicken: it thickens a whole sheet body; the protocol thickens faces of a solid.
    //   - sew: it sews bodies; the protocol sews the faces of a STEP file, which another call
    //     reads.
    //   - normal: at a crease it gives the first face's normal; the protocol asks for none.
    //   - closest: it measures to a body's boundary; the protocol's measures to the solid, and is
    //     zero inside it.
    fn supports(&self) -> Vec<String> {
        [
            "box",
            "cylinder",
            "sphere",
            "torus",
            "cone",
            "extrude",
            "revolve",
            "loft",
            "loft_through",
            "sweep",
            "sweep_path",
            "screw",
            "union",
            "intersection",
            "difference",
            "fillet",
            "fillet_radii",
            "fillet_variable",
            "offset",
            "shell",
            "volume",
            "area",
            "classify",
            "check",
            "centroid",
            "inertia",
            "section",
            "bounding_box",
            "transform",
            "affine",
            "union_all",
            "difference_all",
            "chamfer",
            "chamfer_distances",
            "chamfer_two",
            "fillet_setback",
            "fillet_setback_g2",
            "offset_faces",
            "draft",
            "delete_faces",
            "move_faces",
            "split",
            "read_step",
            "write_step",
            "raycast",
            "project",
            "mesh",
            "display",
            "curvature",
            "distance",
        ]
        .map(String::from)
        .to_vec()
    }
}

fn adapter() -> Solidcore {
    // The suite asks 1e-7 mm; solidcore's default zone is 1e-5, the rest derived from it as its
    // defaults derive them.
    let zone = 1e-7;
    let options = solidcore::KernelOptions {
        tolerances: solidcore::Tolerances {
            zone_tol_3d: zone,
            xsect_tol_3d: 2.0 * zone,
            approx_tol_3d: zone / 2.0,
            ..solidcore::Tolerances::default()
        },
        ..solidcore::KernelOptions::default()
    };
    Solidcore(solidcore::Kernel::new(&options))
}

fn main() -> ExitCode {
    match brep_protocol::serve(&mut adapter()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use brep_protocol::{Kernel, Kind};

    #[test]
    fn circular_section_respects_the_chord_height() {
        let mut k = adapter();
        let rod = k
            .make(&Primitive::Cylinder {
                frame: model::Frame::at([0.; 3]),
                radius: 5.,
                height: 10.,
            })
            .unwrap();
        let tol = 0.01;
        let pieces = k.section(&rod, [0., 0., 5.], [0., 0., 1.], tol).unwrap();
        assert!(!pieces.is_empty());
        for piece in pieces {
            assert!(piece.len() >= 2);
            for pair in piece.windows(2) {
                let mid = (v3(pair[0]) + v3(pair[1])) * 0.5;
                assert!((mid.x.hypot(mid.y) - 5.).abs() <= tol);
            }
        }
    }

    /// A block's upright edges rounded by 3, then its top loop blended by 1 through one named edge.
    /// Inset by `t`, the top's area falls by `P·t − π·t²`, `P` its perimeter: the blend takes off
    /// that over its height.
    #[test]
    fn a_blend_follows_the_smooth_chain_of_its_edge() {
        use std::f64::consts::PI;
        let mut k = adapter();
        let block = k
            .make(&Primitive::Box {
                frame: model::Frame::at([0.0; 3]),
                size: [10.0, 20.0, 30.0],
            })
            .unwrap();
        let uprights = [[0., 0.], [10., 0.], [0., 20.], [10., 20.]].map(|[x, y]| [x, y, 15.]);
        let post = k.fillet(&block, &uprights, 3.0).unwrap();
        let whole = 30. * (200. - (4. - PI) * 9.);
        assert!((k.volume(&post).unwrap() - whole).abs() < 1e-5);
        let perimeter = 2. * 4. + 2. * 14. + 6. * PI;
        let edge = [5., 0., 30.];
        let bevelled = k.chamfer(&post, &[edge], 1.0).unwrap();
        let cut = perimeter / 2. - PI / 3.;
        assert!((k.volume(&bevelled).unwrap() - (whole - cut)).abs() < 1e-5);
        let rounded = k.fillet(&post, &[edge], 1.0).unwrap();
        let cut = perimeter * (1. - PI / 4.) - PI * (5. / 3. - PI / 2.);
        assert!((k.volume(&rounded).unwrap() - (whole - cut)).abs() < 1e-5);
    }

    #[test]
    fn a_plate_grows_past_the_radius_of_its_hole() {
        let mut k = adapter();
        let plate = k
            .make(&Primitive::Box {
                frame: model::Frame::at([0.0; 3]),
                size: [20.0, 20.0, 4.0],
            })
            .unwrap();
        let rod = k
            .make(&Primitive::Cylinder {
                frame: model::Frame::at([10.0, 10.0, -1.0]),
                radius: 2.0,
                height: 6.0,
            })
            .unwrap();
        let drilled = k.difference(&plate, &rod).unwrap();
        assert!(k.offset(&drilled, 3.0).is_ok());
    }

    #[test]
    fn an_arc_past_a_whole_turn_is_refused() {
        let start = std::f64::consts::PI;
        let lp = |sweep: f64| profile::Profile {
            loops: vec![vec![profile::Seg::Arc {
                center: [0.0; 2],
                radius: 5.0,
                start,
                sweep,
            }]],
        };
        assert!(curves(&lp(1.5 * start), 0.0).is_ok());
        assert!(curves(&lp(2.5 * start), 0.0).is_err());
    }

    #[test]
    fn moving_one_face_keeps_the_original_and_checks_the_pick() {
        let mut k = adapter();
        let block = k
            .make(&Primitive::Box {
                frame: model::Frame::at([0.0; 3]),
                size: [10.0, 20.0, 30.0],
            })
            .unwrap();
        let top = [5.0, 10.0, 30.0];
        let lift = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 3.]];
        let taller = k.move_faces(&block, &[top], lift).unwrap();
        assert!((k.volume(&taller).unwrap() - 6600.).abs() < 1e-7);
        // The first column is the rotated normal: x cos(a) + z sin(a) = 10.
        let (s, c) = 0.1_f64.sin_cos();
        let turn = [[c, 0., -s, 0.], [0., 1., 0., 0.], [s, 0., c, 0.]];
        let tilted = k.move_faces(&block, &[[10., 10., 15.]], turn).unwrap();
        let volume = 20. * 30. * (10. - 15. * s) / c;
        assert!((k.volume(&tilted).unwrap() - volume).abs() < 1e-7);
        assert!((k.volume(&block).unwrap() - 6000.).abs() < 1e-7);
        for (picks, kind) in [
            (vec![], Kind::Invalid),
            (vec![[5., 10., 15.]], Kind::Invalid),
            (vec![[0., 10., 30.]], Kind::Unsupported),
            (vec![top, [5., 10., 0.]], Kind::Unsupported),
        ] {
            assert_eq!(k.move_faces(&block, &picks, lift).err().unwrap().kind, kind);
        }
        let mut stretch = lift;
        stretch[0][0] = 2.;
        assert_eq!(
            k.move_faces(&block, &[top], stretch).err().unwrap().kind,
            Kind::Invalid
        );
    }
}
