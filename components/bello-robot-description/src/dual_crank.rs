//! Two independent rotary cranks drive a common output link through two fixed-length rods.
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};
use std::fmt;

use anyhow::{Context, bail};
use nalgebra::{Isometry3, Matrix2, Matrix3, Unit, UnitQuaternion, Vector2, Vector3};
use roxmltree::Node;

use super::XML_NAMESPACE;
use super::{
    Joint, JointKind, JointLimits, finite_attribute, parse_joint_limits, parse_vector,
    positive_attribute, required_attribute,
};

const CLOSURE_TOLERANCE: f64 = 1e-11;
const MOTOR_TOLERANCE: f64 = 1e-7;
const ROOT_TOLERANCE: f64 = 1e-6;
const SINGULAR_TOLERANCE: f64 = 1e-9;
const LIMIT_TOLERANCE: f64 = 1e-8;
const SOLVE_ITERATIONS: usize = 24;
const LINE_SEARCH_ITERATIONS: usize = 8;
const FEEDBACK_OVERTRAVEL: f64 = 0.5_f64.to_radians();

#[derive(Clone, Copy, Debug, Default)]
pub struct DualCrankPose {
    pub pitch: f64,
    pub roll: f64,
}

impl DualCrankPose {
    fn vector(self) -> Vector2<f64> {
        Vector2::new(self.pitch, self.roll)
    }
}

impl From<Vector2<f64>> for DualCrankPose {
    fn from(angles: Vector2<f64>) -> Self {
        Self {
            pitch: angles.x,
            roll: angles.y,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DualCrankError {
    NonFinite,
    Unreachable,
    Singular,
    Ambiguous,
}

impl fmt::Display for DualCrankError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFinite => "non-finite dual-crank input",
            Self::Unreachable => {
                "no dual-crank closure on the configured branch within the pose limits"
            }
            Self::Singular => "singular dual-crank closure",
            Self::Ambiguous => "multiple dual-crank closures on the configured branch",
        })
    }
}

impl std::error::Error for DualCrankError {}

#[derive(Clone, Copy, Debug)]
pub struct DualCrankSolution {
    pub pose: DualCrankPose,
    pub motors: [f64; 2],
    /// Motor velocities = Jacobian times [pitch velocity, roll velocity].
    pub jacobian: Matrix2<f64>,
    inverse: Matrix2<f64>,
}

impl DualCrankSolution {
    pub fn motor_velocity(&self, joint_velocity: [f64; 2]) -> [f64; 2] {
        (self.jacobian * Vector2::from(joint_velocity)).into()
    }

    pub fn joint_velocity(&self, motor_velocity: [f64; 2]) -> [f64; 2] {
        (self.inverse * Vector2::from(motor_velocity)).into()
    }

    /// First-order joint error bounds for independent motor measurement errors.
    pub fn joint_position_tolerance(&self, motor_tolerance: [f64; 2]) -> [f64; 2] {
        (self.inverse.abs() * Vector2::from(motor_tolerance).abs()).into()
    }

    /// Joint torque = Jacobian transpose times motor torque.
    pub fn joint_torque(&self, motor_torque: [f64; 2]) -> [f64; 2] {
        (self.jacobian.transpose() * Vector2::from(motor_torque)).into()
    }

    /// Motor torque = inverse Jacobian transpose times joint torque.
    pub fn motor_torque(&self, joint_torque: [f64; 2]) -> [f64; 2] {
        (self.inverse.transpose() * Vector2::from(joint_torque)).into()
    }
}

#[derive(Clone, Debug)]
pub struct DualCrankInertia {
    pub mass: f64,
    pub com: Vector3<f64>,
    /// Inertia about the center of mass, in kg·m².
    pub tensor: Matrix3<f64>,
}

#[derive(Clone, Debug)]
pub struct DualCrankRod {
    pub coordinate: String,
    /// Shaft point, shaft direction and neutral crank pin use the fixed pitch-zero frame.
    pub shaft_origin: Vector3<f64>,
    pub shaft_axis: Unit<Vector3<f64>>,
    pub crank_pin: Vector3<f64>,
    /// Pin position in the roll joint's child frame.
    pub output_pin: Vector3<f64>,
    pub length: f64,
    /// Motor coordinate = neutral + direction × shaft angle.
    pub direction: f64,
    pub neutral: f64,
    pub limits: JointLimits,
    /// Center of mass relative to shaft origin, with axes parallel to the CAD frame.
    pub crank_inertia: DualCrankInertia,
    /// Center of mass relative to the neutral crank pin, with axes parallel to the CAD frame.
    pub rod_inertia: DualCrankInertia,
    /// Housing contribution to the original roll child inertia, in that frame.
    pub output_housing_inertia: DualCrankInertia,
    /// Crank and proximal housing contribution to the original base inertia, in the base frame.
    pub base_inertia: DualCrankInertia,
    branch_sign: f64,
    axial_center: Vector3<f64>,
    radial: Vector3<f64>,
    tangent: Vector3<f64>,
}

impl DualCrankRod {
    pub fn shaft_angle(&self, motor: f64) -> f64 {
        self.direction * (motor - self.neutral)
    }

    /// Rotating crank pin in the fixed pitch-zero frame.
    pub fn crank_at(&self, motor: f64) -> Vector3<f64> {
        let (sin, cos) = self.shaft_angle(motor).sin_cos();
        self.axial_center + cos * self.radial + sin * self.tangent
    }

    fn motor_at(&self, output: Vector3<f64>) -> Result<f64, DualCrankError> {
        // Intersect the crank circle with a sphere centered on the output pin.
        let delta = output - self.axial_center;
        let a = delta.dot(&self.radial);
        let b = delta.dot(&self.tangent);
        let amplitude = a.hypot(b);
        let target =
            (delta.norm_squared() + self.radial.norm_squared() - self.length.powi(2)) / 2.0;
        let epsilon = 1e-13 * self.length * self.radial.norm();
        if target.abs() > amplitude + epsilon {
            return Err(DualCrankError::Unreachable);
        }
        if amplitude - target.abs() <= epsilon {
            return Err(DualCrankError::Singular);
        }
        let angle = b.atan2(a) + self.branch_sign * (target / amplitude).acos();
        let angle = (angle + PI).rem_euclid(TAU) - PI;
        let motor = self.neutral + self.direction * angle;
        if motor < self.limits.lower - LIMIT_TOLERANCE
            || motor > self.limits.upper + LIMIT_TOLERANCE
        {
            return Err(DualCrankError::Unreachable);
        }
        Ok(motor)
    }
}

#[derive(Clone, Debug)]
pub struct DualCrank {
    pub name: String,
    /// Joint and pose order is pitch, then roll.
    pub joints: [String; 2],
    pub rods: [DualCrankRod; 2],
    pub source: String,
    pub sha256: String,
    pub placement: String,
    pub encoder_zero: String,
    pub inertia_source: String,
    pitch_axis: Unit<Vector3<f64>>,
    roll_origin: Isometry3<f64>,
    roll_axis: Unit<Vector3<f64>>,
    lower: Vector2<f64>,
    upper: Vector2<f64>,
    neutral_orientation: f64,
}

impl DualCrank {
    pub fn contains_pose(&self, pose: DualCrankPose) -> bool {
        self.within_limits(pose.vector(), LIMIT_TOLERANCE)
    }

    fn within_limits(&self, pose: Vector2<f64>, margin: f64) -> bool {
        (0..2).all(|i| pose[i] >= self.lower[i] - margin && pose[i] <= self.upper[i] + margin)
    }

    /// Motor coordinates on the configured branch and the local velocity Jacobian.
    pub fn motors(&self, pose: DualCrankPose) -> Result<DualCrankSolution, DualCrankError> {
        let angles = pose.vector();
        if !angles.iter().all(|q| q.is_finite()) {
            return Err(DualCrankError::NonFinite);
        }
        if !self.contains_pose(pose) {
            return Err(DualCrankError::Unreachable);
        }
        self.motors_on_branch(pose)
    }

    /// Shaft equilibrium for a reference pose within one turn around CAD neutral.
    /// The configured shaft bounds and assembly branch apply beyond the joint stops.
    pub fn reference_motors(
        &self,
        pose: DualCrankPose,
    ) -> Result<DualCrankSolution, DualCrankError> {
        let angles = pose.vector();
        if !angles.iter().all(|q| q.is_finite()) {
            return Err(DualCrankError::NonFinite);
        }
        if !angles.iter().all(|q| (-PI..=PI).contains(q)) {
            return Err(DualCrankError::Unreachable);
        }
        self.motors_on_branch(pose)
    }

    fn motors_on_branch(&self, pose: DualCrankPose) -> Result<DualCrankSolution, DualCrankError> {
        let (pins, derivatives) = self.output_pins(pose);
        let motors = [
            self.rods[0].motor_at(pins[0])?,
            self.rods[1].motor_at(pins[1])?,
        ];
        let cranks = std::array::from_fn(|i| self.rods[i].crank_at(motors[i]));
        self.neutral_branch(self.solution(pose, motors, cranks, pins, derivatives)?)
    }

    fn solution(
        &self,
        pose: DualCrankPose,
        motors: [f64; 2],
        cranks: [Vector3<f64>; 2],
        pins: [Vector3<f64>; 2],
        derivatives: [[Vector3<f64>; 2]; 2],
    ) -> Result<DualCrankSolution, DualCrankError> {
        let mut jacobian = Matrix2::zeros();
        let mut toggle = false;
        for (i, rod) in self.rods.iter().enumerate() {
            let crank = cranks[i];
            let rod_vector = pins[i] - crank;
            let crank_velocity = rod.shaft_axis.cross(&(crank - rod.shaft_origin));
            let projection = rod_vector.dot(&crank_velocity);
            let epsilon = SINGULAR_TOLERANCE * rod.length * rod.radial.norm();
            // At phase ± gap, dcrank/dshaft projected onto the rod has the opposite sign.
            if projection * rod.branch_sign > epsilon {
                return Err(DualCrankError::Unreachable);
            }
            if projection.abs() <= epsilon {
                toggle = true;
                continue;
            }
            for j in 0..2 {
                jacobian[(i, j)] =
                    rod_vector.dot(&derivatives[i][j]) / (rod.direction * projection);
            }
        }
        if toggle {
            return Err(DualCrankError::Singular);
        }
        let inverse = checked_inverse(jacobian).ok_or(DualCrankError::Singular)?;
        Ok(DualCrankSolution {
            pose,
            motors,
            jacobian,
            inverse,
        })
    }

    fn neutral_branch(
        &self,
        solution: DualCrankSolution,
    ) -> Result<DualCrankSolution, DualCrankError> {
        if solution.jacobian.determinant() * self.neutral_orientation < 0.0 {
            return Err(DualCrankError::Unreachable);
        }
        Ok(solution)
    }

    /// Reconstruct the pitch and roll of a motor pair. Pass the last accepted
    /// pose for sequential samples and None after a reset or missing samples.
    pub fn solve(
        &self,
        motors: [f64; 2],
        previous: Option<DualCrankPose>,
    ) -> Result<DualCrankSolution, DualCrankError> {
        if !motors.iter().all(|m| m.is_finite()) {
            return Err(DualCrankError::NonFinite);
        }
        if self
            .rods
            .iter()
            .zip(motors)
            .any(|(rod, motor)| !(-PI..PI).contains(&rod.shaft_angle(motor)))
        {
            return Err(DualCrankError::Unreachable);
        }
        let cranks = std::array::from_fn(|i| self.rods[i].crank_at(motors[i]));
        let lower = self.lower.add_scalar(-FEEDBACK_OVERTRAVEL);
        let upper = self.upper.add_scalar(FEEDBACK_OVERTRAVEL);
        let clamp = |pose: Vector2<f64>| pose.sup(&lower).inf(&upper);
        let mut solution: Option<DualCrankSolution> = None;
        let mut singular = false;
        let center = (lower + upper) * 0.5;
        let boundary = [lower.x, center.x, upper.x].into_iter().flat_map(|pitch| {
            [lower.y, center.y, upper.y]
                .into_iter()
                .map(move |roll| Vector2::new(pitch, roll))
                .filter(|pose| *pose != center)
        });
        let seeds = previous
            .filter(|pose| self.within_limits(pose.vector(), FEEDBACK_OVERTRAVEL))
            .map(DualCrankPose::vector)
            .into_iter()
            .chain([Vector2::zeros()])
            .chain(boundary);
        // Keep checking boundary starts even when the previous pose converges.
        // A warm start must not hide a second closure.
        for seed in seeds {
            let Some(pose) = self.solve_closure(cranks, seed, clamp) else {
                continue;
            };
            if solution.is_some_and(|other| (other.pose.vector() - pose).amax() <= ROOT_TOLERANCE) {
                continue;
            }
            let (pins, derivatives) = self.output_pins(pose.into());
            let candidate = match self.solution(pose.into(), motors, cranks, pins, derivatives) {
                Ok(candidate) => candidate,
                Err(DualCrankError::Singular) => {
                    singular = true;
                    continue;
                }
                Err(_) => continue,
            };
            if solution.is_some() {
                return Err(DualCrankError::Ambiguous);
            }
            solution = Some(candidate);
        }
        if singular {
            return Err(DualCrankError::Singular);
        }
        self.neutral_branch(solution.ok_or(DualCrankError::Unreachable)?)
    }

    fn solve_closure(
        &self,
        cranks: [Vector3<f64>; 2],
        seed: Vector2<f64>,
        clamp: impl Fn(Vector2<f64>) -> Vector2<f64>,
    ) -> Option<Vector2<f64>> {
        let mut pose = seed;
        let (mut residual, mut derivative) = self.closure(cranks, pose.into());
        for _ in 0..SOLVE_ITERATIONS {
            if residual.amax() <= CLOSURE_TOLERANCE {
                return Some(pose);
            }
            let mut step = checked_inverse(derivative)? * residual;
            for attempt in 1..=LINE_SEARCH_ITERATIONS {
                let next = clamp(pose - step);
                // A smaller step in the same direction will also clamp to this pose.
                if next == pose {
                    return None;
                }
                let (next_residual, next_derivative) = self.closure(cranks, next.into());
                if next_residual.norm_squared() < residual.norm_squared() {
                    (pose, residual, derivative) = (next, next_residual, next_derivative);
                    break;
                }
                if attempt == LINE_SEARCH_ITERATIONS {
                    return None;
                }
                step *= 0.5;
            }
        }
        (residual.amax() <= CLOSURE_TOLERANCE).then_some(pose)
    }

    fn closure(
        &self,
        cranks: [Vector3<f64>; 2],
        pose: DualCrankPose,
    ) -> (Vector2<f64>, Matrix2<f64>) {
        let (pins, derivatives) = self.output_pins(pose);
        let mut residual = Vector2::zeros();
        let mut derivative = Matrix2::zeros();
        for (i, rod) in self.rods.iter().enumerate() {
            let delta = pins[i] - cranks[i];
            let inverse_length = rod.length.recip();
            residual[i] = 0.5 * inverse_length * (delta.norm_squared() - rod.length.powi(2));
            for j in 0..2 {
                derivative[(i, j)] = inverse_length * delta.dot(&derivatives[i][j]);
            }
        }
        (residual, derivative)
    }

    fn output_pins(&self, pose: DualCrankPose) -> ([Vector3<f64>; 2], [[Vector3<f64>; 2]; 2]) {
        let pitch = UnitQuaternion::from_axis_angle(&self.pitch_axis, pose.pitch);
        let roll = UnitQuaternion::from_axis_angle(&self.roll_axis, pose.roll);
        let roll_pivot = pitch * self.roll_origin.translation.vector;
        let roll_frame = pitch * self.roll_origin.rotation;
        let roll_axis = roll_frame * self.roll_axis.as_ref();
        let rotation = roll_frame * roll;
        let arms = self.rods.each_ref().map(|rod| rotation * rod.output_pin);
        let pins = arms.map(|arm| roll_pivot + arm);
        let derivatives =
            std::array::from_fn(|i| [self.pitch_axis.cross(&pins[i]), roll_axis.cross(&arms[i])]);
        (pins, derivatives)
    }
}

fn checked_inverse(matrix: Matrix2<f64>) -> Option<Matrix2<f64>> {
    let determinant = matrix.determinant().abs();
    let scale = matrix.norm_squared();
    if !determinant.is_finite() || !scale.is_finite() || determinant <= SINGULAR_TOLERANCE * scale {
        return None;
    }
    matrix.try_inverse()
}

pub(super) fn parse<'a>(
    robot: Node<'a, '_>,
    joints: &BTreeMap<String, Joint>,
    mut driven: BTreeSet<&'a str>,
    mut coordinates: BTreeSet<&'a str>,
) -> anyhow::Result<Vec<DualCrank>> {
    let mut result = Vec::new();
    let mut names = BTreeSet::new();
    for node in robot.children().filter(|node| {
        node.has_tag_name((XML_NAMESPACE, "dual_crank"))
            || node.has_tag_name((XML_NAMESPACE, "ankle"))
    }) {
        let legacy = node.has_tag_name((XML_NAMESPACE, "ankle"));
        let name = required_attribute(node, "name")?;
        let joint_names = [
            required_attribute(node, "pitch")?,
            required_attribute(node, "roll")?,
        ];
        if !names.insert(name) {
            bail!("duplicate dual-crank {name:?}");
        }
        for joint in joint_names {
            if !driven.insert(joint) {
                bail!("dual-crank joint {joint:?} already belongs to a mechanism");
            }
        }
        let pitch = joints
            .get(joint_names[0])
            .with_context(|| format!("unknown dual-crank pitch joint {:?}", joint_names[0]))?;
        let roll = joints
            .get(joint_names[1])
            .with_context(|| format!("unknown dual-crank roll joint {:?}", joint_names[1]))?;
        if pitch.kind != JointKind::Revolute
            || roll.kind != JointKind::Revolute
            || pitch.child != roll.parent
        {
            bail!("dual-crank {name:?} needs consecutive revolute pitch and roll joints");
        }
        let limits = [pitch, roll].map(|joint| joint.limits.as_ref().unwrap());
        if limits
            .iter()
            .any(|l| l.lower >= 0.0 || l.upper <= 0.0 || l.upper - l.lower >= TAU)
        {
            bail!("dual-crank {name:?} needs single-turn joint limits around CAD neutral");
        }
        let rods = node
            .children()
            .filter(|child| child.has_tag_name((XML_NAMESPACE, "rod")))
            .map(|node| {
                let coordinate = required_attribute(node, "coordinate")?;
                if joints.contains_key(coordinate) || !coordinates.insert(coordinate) {
                    bail!("dual-crank motor coordinate {coordinate:?} is already owned");
                }
                parse_rod(node, coordinate, legacy)
            })
            .collect::<anyhow::Result<Vec<_>>>()?
            .try_into()
            .map_err(|_| anyhow::anyhow!("dual-crank {name:?} needs exactly two rods"))?;
        let mut linkage = DualCrank {
            name: name.to_owned(),
            joints: joint_names.map(str::to_owned),
            rods,
            source: required_attribute(node, "source")?.to_owned(),
            sha256: required_attribute(node, "sha256")?.to_owned(),
            placement: required_attribute(node, "placement")?.to_owned(),
            encoder_zero: required_attribute(node, "encoder_zero")?.to_owned(),
            inertia_source: required_attribute(node, "inertia_source")?.to_owned(),
            pitch_axis: pitch.axis,
            roll_origin: roll.origin,
            roll_axis: roll.axis,
            lower: Vector2::new(limits[0].lower, limits[1].lower),
            upper: Vector2::new(limits[0].upper, limits[1].upper),
            neutral_orientation: 0.0,
        };
        let neutral = linkage
            .motors(DualCrankPose::default())
            .with_context(|| format!("dual-crank {name:?} has no nonsingular CAD neutral pose"))?;
        if linkage
            .rods
            .iter()
            .zip(neutral.motors)
            .any(|(rod, motor)| (rod.neutral - motor).abs() > MOTOR_TOLERANCE)
        {
            bail!("dual-crank {name:?} assembly branch does not pass through CAD neutral");
        }
        linkage.neutral_orientation = neutral.jacobian.determinant().signum();
        result.push(linkage);
    }
    Ok(result)
}

fn parse_rod(node: Node<'_, '_>, coordinate: &str, legacy: bool) -> anyhow::Result<DualCrankRod> {
    let vector = |name| parse_vector(required_attribute(node, name)?);
    let shaft_origin = vector("shaft_origin")?;
    let shaft_axis = Unit::try_new(vector("shaft_axis")?, 1e-12)
        .with_context(|| format!("dual-crank motor {coordinate:?} has a zero shaft axis"))?;
    let crank_pin = vector("crank_pin")?;
    let arm = crank_pin - shaft_origin;
    let axial = shaft_axis.as_ref() * shaft_axis.dot(&arm);
    let radial = arm - axial;
    if radial.norm() <= 1e-12 {
        bail!("dual-crank motor {coordinate:?} has zero crank radius");
    }
    let direction = finite_attribute(node, "direction")?;
    if direction != 1.0 && direction != -1.0 {
        bail!("dual-crank motor {coordinate:?} direction must be 1 or -1");
    }
    let neutral = finite_attribute(node, "neutral")?;
    let limits = parse_joint_limits(node, coordinate)?;
    if neutral <= limits.lower || neutral >= limits.upper {
        bail!("dual-crank motor {coordinate:?} limits must contain CAD neutral");
    }
    let branch_sign = match required_attribute(node, "branch")? {
        "minus" => -1.0,
        "plus" => 1.0,
        branch => bail!("unknown dual-crank assembly branch {branch:?}"),
    };
    let (pin, housing, base) = if legacy {
        ("foot_pin", "foot_housing_inertia", "shin_inertia")
    } else {
        ("output_pin", "output_housing_inertia", "base_inertia")
    };
    Ok(DualCrankRod {
        coordinate: coordinate.to_owned(),
        shaft_origin,
        shaft_axis,
        crank_pin,
        output_pin: vector(pin)?,
        length: positive_attribute(node, "length")?,
        direction,
        neutral,
        limits,
        branch_sign,
        crank_inertia: parse_inertia(node, "crank_inertia")?,
        rod_inertia: parse_inertia(node, "rod_inertia")?,
        output_housing_inertia: parse_inertia(node, housing)?,
        base_inertia: parse_inertia(node, base)?,
        axial_center: shaft_origin + axial,
        radial,
        tangent: shaft_axis.cross(&radial),
    })
}

fn parse_inertia(rod: Node<'_, '_>, name: &str) -> anyhow::Result<DualCrankInertia> {
    let mut children = rod
        .children()
        .filter(|n| n.has_tag_name((XML_NAMESPACE, name)));
    let node = children
        .next()
        .with_context(|| format!("dual-crank rod needs {name}"))?;
    if children.next().is_some() {
        bail!("dual-crank rod has duplicate {name}");
    }
    let values = required_attribute(node, "tensor")?
        .split_whitespace()
        .map(str::parse::<f64>)
        .collect::<Result<Vec<_>, _>>()?;
    let [xx, yy, zz, xy, xz, yz] = values.as_slice() else {
        bail!("{name} needs six tensor entries");
    };
    let tensor = Matrix3::new(*xx, *xy, *xz, *xy, *yy, *yz, *xz, *yz, *zz);
    if !tensor.iter().all(|x| x.is_finite()) {
        bail!("{name} tensor must be finite");
    }
    let moments = tensor.symmetric_eigen().eigenvalues;
    if moments.min() <= 0. || 2. * moments.max() > moments.sum() {
        bail!("{name} needs positive principal moments satisfying the triangle inequality");
    }
    Ok(DualCrankInertia {
        mass: positive_attribute(node, "mass")?,
        com: parse_vector(required_attribute(node, "com")?)?,
        tensor,
    })
}
