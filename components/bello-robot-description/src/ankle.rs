use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};
use std::fmt;

use anyhow::{Context, bail};
use nalgebra::{Isometry3, Matrix2, Matrix3, Unit, UnitQuaternion, Vector2, Vector3};
use roxmltree::Node;

use super::slider_crank::XML_NAMESPACE;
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
// Allow quantized measurements near a URDF limit. Command callers use contains_pose.
const FEEDBACK_MARGIN: f64 = 0.005;

#[derive(Clone, Copy, Debug, Default)]
pub struct AnklePose {
    pub pitch: f64,
    pub roll: f64,
}

impl AnklePose {
    fn vector(self) -> Vector2<f64> {
        Vector2::new(self.pitch, self.roll)
    }
}

impl From<Vector2<f64>> for AnklePose {
    fn from(angles: Vector2<f64>) -> Self {
        Self {
            pitch: angles.x,
            roll: angles.y,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AnkleError {
    NonFinite,
    Unreachable,
    Singular,
    Ambiguous,
}

impl fmt::Display for AnkleError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NonFinite => "non-finite ankle input",
            Self::Unreachable => "no ankle closure on the configured branch within the pose limits",
            Self::Singular => "singular ankle closure",
            Self::Ambiguous => "multiple ankle closures on the configured branch",
        })
    }
}

impl std::error::Error for AnkleError {}

#[derive(Clone, Copy, Debug)]
pub struct AnkleSolution {
    pub pose: AnklePose,
    pub motors: [f64; 2],
    /// Motor velocities = Jacobian times [pitch velocity, roll velocity].
    pub jacobian: Matrix2<f64>,
    inverse: Matrix2<f64>,
}

impl AnkleSolution {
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
}

#[derive(Clone, Debug)]
pub struct AnkleInertia {
    pub mass: f64,
    pub com: Vector3<f64>,
    /// Inertia about the center of mass, in kg·m².
    pub tensor: Matrix3<f64>,
}

#[derive(Clone, Copy, Debug)]
enum AssemblyRoot {
    Minus,
    Plus,
}

impl AssemblyRoot {
    fn sign(self) -> f64 {
        match self {
            Self::Minus => -1.0,
            Self::Plus => 1.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct AnkleRod {
    pub coordinate: String,
    /// Shaft point, shaft direction and neutral crank pin use the fixed pitch-zero frame.
    pub shaft_origin: Vector3<f64>,
    pub shaft_axis: Unit<Vector3<f64>>,
    pub crank_pin: Vector3<f64>,
    /// Pin position in the roll joint's child frame.
    pub foot_pin: Vector3<f64>,
    pub length: f64,
    /// Motor coordinate = neutral + direction × shaft angle.
    pub direction: f64,
    pub neutral: f64,
    pub limits: JointLimits,
    /// Center of mass relative to shaft origin, with axes parallel to the CAD frame.
    pub crank_inertia: AnkleInertia,
    /// Center of mass relative to the neutral crank pin, with axes parallel to the CAD frame.
    pub rod_inertia: AnkleInertia,
    /// Housing contribution to the original roll child inertia, in that frame.
    pub foot_housing_inertia: AnkleInertia,
    /// Crank and proximal housing contribution to the original shin inertia, in the shin frame.
    pub shin_inertia: AnkleInertia,
    root: AssemblyRoot,
    axial_center: Vector3<f64>,
    radial: Vector3<f64>,
    tangent: Vector3<f64>,
}

impl AnkleRod {
    pub fn shaft_angle(&self, motor: f64) -> f64 {
        self.direction * (motor - self.neutral)
    }

    /// Rotating crank pin in the fixed pitch-zero frame.
    pub fn crank_at(&self, motor: f64) -> Vector3<f64> {
        let (sin, cos) = self.shaft_angle(motor).sin_cos();
        self.axial_center + cos * self.radial + sin * self.tangent
    }

    fn motor_at(&self, foot: Vector3<f64>) -> Result<f64, AnkleError> {
        // Intersect the crank circle with a sphere centered on the foot pin.
        let delta = foot - self.axial_center;
        let a = delta.dot(&self.radial);
        let b = delta.dot(&self.tangent);
        let amplitude = a.hypot(b);
        let target =
            (delta.norm_squared() + self.radial.norm_squared() - self.length.powi(2)) / 2.0;
        let epsilon = 1e-13 * self.length * self.radial.norm();
        if target.abs() > amplitude + epsilon {
            return Err(AnkleError::Unreachable);
        }
        if amplitude - target.abs() <= epsilon {
            return Err(AnkleError::Singular);
        }
        let angle = b.atan2(a) + self.root.sign() * (target / amplitude).acos();
        let angle = (angle + PI).rem_euclid(TAU) - PI;
        Ok(self.neutral + self.direction * angle)
    }
}

#[derive(Clone, Debug)]
pub struct Ankle {
    pub name: String,
    /// Joint and pose order is pitch, then roll.
    pub joints: [String; 2],
    pub rods: [AnkleRod; 2],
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

impl Ankle {
    pub fn contains_pose(&self, pose: AnklePose) -> bool {
        self.within_limits(pose.vector(), LIMIT_TOLERANCE)
    }

    fn within_limits(&self, pose: Vector2<f64>, margin: f64) -> bool {
        (0..2).all(|i| pose[i] >= self.lower[i] - margin && pose[i] <= self.upper[i] + margin)
    }

    /// Motor coordinates on the configured branch and the local velocity Jacobian.
    pub fn motors(&self, pose: AnklePose) -> Result<AnkleSolution, AnkleError> {
        let angles = pose.vector();
        if !angles.iter().all(|q| q.is_finite()) {
            return Err(AnkleError::NonFinite);
        }
        if !self.contains_pose(pose) {
            return Err(AnkleError::Unreachable);
        }
        let (feet, derivatives) = self.foot_pins(pose);
        let motors = [
            self.rods[0].motor_at(feet[0])?,
            self.rods[1].motor_at(feet[1])?,
        ];
        let cranks = std::array::from_fn(|i| self.rods[i].crank_at(motors[i]));
        self.neutral_branch(self.solution(pose, motors, cranks, feet, derivatives)?)
    }

    fn solution(
        &self,
        pose: AnklePose,
        motors: [f64; 2],
        cranks: [Vector3<f64>; 2],
        feet: [Vector3<f64>; 2],
        derivatives: [[Vector3<f64>; 2]; 2],
    ) -> Result<AnkleSolution, AnkleError> {
        let mut jacobian = Matrix2::zeros();
        let mut toggle = false;
        for (i, rod) in self.rods.iter().enumerate() {
            let crank = cranks[i];
            let rod_vector = feet[i] - crank;
            let crank_velocity = rod.shaft_axis.cross(&(crank - rod.shaft_origin));
            let projection = rod_vector.dot(&crank_velocity);
            let epsilon = SINGULAR_TOLERANCE * rod.length * rod.radial.norm();
            // At phase ± gap, dcrank/dshaft projected onto the rod has the opposite sign.
            if projection * rod.root.sign() > epsilon {
                return Err(AnkleError::Unreachable);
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
            return Err(AnkleError::Singular);
        }
        let inverse = checked_inverse(jacobian).ok_or(AnkleError::Singular)?;
        Ok(AnkleSolution {
            pose,
            motors,
            jacobian,
            inverse,
        })
    }

    fn neutral_branch(&self, solution: AnkleSolution) -> Result<AnkleSolution, AnkleError> {
        if solution.jacobian.determinant() * self.neutral_orientation < 0.0 {
            return Err(AnkleError::Unreachable);
        }
        Ok(solution)
    }

    /// Reconstruct the pitch and roll of a motor pair. Pass the last accepted
    /// pose for sequential samples and None after a reset or missing samples.
    pub fn solve(
        &self,
        motors: [f64; 2],
        previous: Option<AnklePose>,
    ) -> Result<AnkleSolution, AnkleError> {
        if !motors.iter().all(|m| m.is_finite()) {
            return Err(AnkleError::NonFinite);
        }
        if self
            .rods
            .iter()
            .zip(motors)
            .any(|(rod, motor)| !(-PI..PI).contains(&rod.shaft_angle(motor)))
        {
            return Err(AnkleError::Unreachable);
        }
        let cranks = std::array::from_fn(|i| self.rods[i].crank_at(motors[i]));
        let lower = self.lower.add_scalar(-FEEDBACK_MARGIN);
        let upper = self.upper.add_scalar(FEEDBACK_MARGIN);
        let clamp = |pose: Vector2<f64>| pose.sup(&lower).inf(&upper);
        let mut solution: Option<AnkleSolution> = None;
        let mut singular = false;
        let center = (lower + upper) * 0.5;
        let boundary = [lower.x, center.x, upper.x].into_iter().flat_map(|pitch| {
            [lower.y, center.y, upper.y]
                .into_iter()
                .map(move |roll| Vector2::new(pitch, roll))
                .filter(|pose| *pose != center)
        });
        let seeds = previous
            .filter(|pose| self.within_limits(pose.vector(), FEEDBACK_MARGIN))
            .map(AnklePose::vector)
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
            let (feet, derivatives) = self.foot_pins(pose.into());
            let candidate = match self.solution(pose.into(), motors, cranks, feet, derivatives) {
                Ok(candidate) => candidate,
                Err(AnkleError::Singular) => {
                    singular = true;
                    continue;
                }
                Err(_) => continue,
            };
            if solution.is_some() {
                return Err(AnkleError::Ambiguous);
            }
            solution = Some(candidate);
        }
        if singular {
            return Err(AnkleError::Singular);
        }
        self.neutral_branch(solution.ok_or(AnkleError::Unreachable)?)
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
            let mut accepted = false;
            for _ in 0..LINE_SEARCH_ITERATIONS {
                let next = clamp(pose - step);
                let (next_residual, next_derivative) = self.closure(cranks, next.into());
                if next_residual.norm_squared() < residual.norm_squared() {
                    pose = next;
                    residual = next_residual;
                    derivative = next_derivative;
                    accepted = true;
                    break;
                }
                step *= 0.5;
            }
            if !accepted {
                return None;
            }
        }
        (residual.amax() <= CLOSURE_TOLERANCE).then_some(pose)
    }

    fn closure(&self, cranks: [Vector3<f64>; 2], pose: AnklePose) -> (Vector2<f64>, Matrix2<f64>) {
        let (feet, derivatives) = self.foot_pins(pose);
        let mut residual = Vector2::zeros();
        let mut derivative = Matrix2::zeros();
        for (i, rod) in self.rods.iter().enumerate() {
            let delta = feet[i] - cranks[i];
            residual[i] = (delta.norm_squared() - rod.length.powi(2)) / (2.0 * rod.length);
            for j in 0..2 {
                derivative[(i, j)] = delta.dot(&derivatives[i][j]) / rod.length;
            }
        }
        (residual, derivative)
    }

    fn foot_pins(&self, pose: AnklePose) -> ([Vector3<f64>; 2], [[Vector3<f64>; 2]; 2]) {
        let pitch = UnitQuaternion::from_axis_angle(&self.pitch_axis, pose.pitch);
        let roll = UnitQuaternion::from_axis_angle(&self.roll_axis, pose.roll);
        let roll_pivot = pitch * self.roll_origin.translation.vector;
        let roll_axis = pitch * self.roll_origin.rotation * self.roll_axis.as_ref();
        let rotation = pitch * self.roll_origin.rotation * roll;
        let arms = self.rods.each_ref().map(|rod| rotation * rod.foot_pin);
        let feet = arms.map(|arm| roll_pivot + arm);
        let derivatives =
            std::array::from_fn(|i| [self.pitch_axis.cross(&feet[i]), roll_axis.cross(&arms[i])]);
        (feet, derivatives)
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
) -> anyhow::Result<Vec<Ankle>> {
    let mut result = Vec::new();
    let mut names = BTreeSet::new();
    for node in robot
        .children()
        .filter(|node| node.has_tag_name((XML_NAMESPACE, "ankle")))
    {
        let name = required_attribute(node, "name")?;
        let joint_names = [
            required_attribute(node, "pitch")?,
            required_attribute(node, "roll")?,
        ];
        if !names.insert(name) {
            bail!("duplicate ankle {name:?}");
        }
        for joint in joint_names {
            if !driven.insert(joint) {
                bail!("ankle joint {joint:?} already belongs to a mechanism");
            }
        }
        let pitch = joints
            .get(joint_names[0])
            .with_context(|| format!("unknown ankle pitch joint {:?}", joint_names[0]))?;
        let roll = joints
            .get(joint_names[1])
            .with_context(|| format!("unknown ankle roll joint {:?}", joint_names[1]))?;
        if pitch.kind != JointKind::Revolute
            || roll.kind != JointKind::Revolute
            || pitch.child != roll.parent
        {
            bail!("ankle {name:?} needs consecutive revolute pitch and roll joints");
        }
        let limits = [pitch, roll].map(|joint| joint.limits.as_ref().unwrap());
        if limits
            .iter()
            .any(|l| l.lower >= 0.0 || l.upper <= 0.0 || l.upper - l.lower >= TAU)
        {
            bail!("ankle {name:?} needs single-turn joint limits around CAD neutral");
        }
        let rods = node
            .children()
            .filter(|child| child.has_tag_name((XML_NAMESPACE, "rod")))
            .map(|node| {
                let coordinate = required_attribute(node, "coordinate")?;
                if joints.contains_key(coordinate) || !coordinates.insert(coordinate) {
                    bail!("ankle motor coordinate {coordinate:?} is already owned");
                }
                parse_rod(node, coordinate)
            })
            .collect::<anyhow::Result<Vec<_>>>()?
            .try_into()
            .map_err(|_| anyhow::anyhow!("ankle {name:?} needs exactly two rods"))?;
        let mut ankle = Ankle {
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
        let neutral = ankle
            .motors(AnklePose::default())
            .with_context(|| format!("ankle {name:?} has no nonsingular CAD neutral pose"))?;
        if ankle
            .rods
            .iter()
            .zip(neutral.motors)
            .any(|(rod, motor)| (rod.neutral - motor).abs() > MOTOR_TOLERANCE)
        {
            bail!("ankle {name:?} assembly branch does not pass through CAD neutral");
        }
        ankle.neutral_orientation = neutral.jacobian.determinant().signum();
        result.push(ankle);
    }
    Ok(result)
}

fn parse_rod(node: Node<'_, '_>, coordinate: &str) -> anyhow::Result<AnkleRod> {
    let vector = |name| parse_vector(required_attribute(node, name)?);
    let shaft_origin = vector("shaft_origin")?;
    let shaft_axis = Unit::try_new(vector("shaft_axis")?, 1e-12)
        .with_context(|| format!("ankle motor {coordinate:?} has a zero shaft axis"))?;
    let crank_pin = vector("crank_pin")?;
    let arm = crank_pin - shaft_origin;
    let axial = shaft_axis.as_ref() * shaft_axis.dot(&arm);
    let radial = arm - axial;
    if radial.norm() <= 1e-12 {
        bail!("ankle motor {coordinate:?} has zero crank radius");
    }
    let direction = finite_attribute(node, "direction")?;
    if direction != 1.0 && direction != -1.0 {
        bail!("ankle motor {coordinate:?} direction must be 1 or -1");
    }
    let neutral = finite_attribute(node, "neutral")?;
    let limits = parse_joint_limits(node, coordinate)?;
    if neutral <= limits.lower || neutral >= limits.upper {
        bail!("ankle motor {coordinate:?} limits must contain CAD neutral");
    }
    let root = match required_attribute(node, "branch")? {
        "minus" => AssemblyRoot::Minus,
        "plus" => AssemblyRoot::Plus,
        branch => bail!("unknown ankle assembly branch {branch:?}"),
    };
    Ok(AnkleRod {
        coordinate: coordinate.to_owned(),
        shaft_origin,
        shaft_axis,
        crank_pin,
        foot_pin: vector("foot_pin")?,
        length: positive_attribute(node, "length")?,
        direction,
        neutral,
        limits,
        root,
        crank_inertia: parse_inertia(node, "crank_inertia")?,
        rod_inertia: parse_inertia(node, "rod_inertia")?,
        foot_housing_inertia: parse_inertia(node, "foot_housing_inertia")?,
        shin_inertia: parse_inertia(node, "shin_inertia")?,
        axial_center: shaft_origin + axial,
        radial,
        tangent: shaft_axis.cross(&radial),
    })
}

fn parse_inertia(rod: Node<'_, '_>, name: &str) -> anyhow::Result<AnkleInertia> {
    let mut children = rod
        .children()
        .filter(|n| n.has_tag_name((XML_NAMESPACE, name)));
    let node = children
        .next()
        .with_context(|| format!("ankle rod needs {name}"))?;
    if children.next().is_some() {
        bail!("ankle rod has duplicate {name}");
    }
    let values = required_attribute(node, "tensor")?
        .split_whitespace()
        .map(str::parse::<f64>)
        .collect::<Result<Vec<_>, _>>()?;
    let [xx, yy, zz, xy, xz, yz] = values.as_slice() else {
        bail!("{name} needs six tensor entries");
    };
    let tensor = Matrix3::new(*xx, *xy, *xz, *xy, *yy, *yz, *xz, *yz, *zz);
    if !tensor.iter().all(|x| x.is_finite()) || tensor.cholesky().is_none() {
        bail!("{name} tensor must be finite and positive definite");
    }
    Ok(AnkleInertia {
        mass: positive_attribute(node, "mass")?,
        com: parse_vector(required_attribute(node, "com")?)?,
        tensor,
    })
}
