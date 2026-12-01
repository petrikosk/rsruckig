use rsruckig::prelude::*;

use float_eq::assert_float_eq;
use rsruckig::input_parameter::{ControlInterface, DurationDiscretization, Synchronization};
use rsruckig::trajectory::Trajectory;

fn almost_equal_vecs(a: &[f64], b: &[f64], epsilon: f64) -> bool {
    if a.len() != b.len() {
        panic!(
            "Length mismatch: left vector has length {}, right vector has length {}",
            a.len(),
            b.len()
        );
    }

    for (i, (x, y)) in a.iter().zip(b.iter()).enumerate() {
        if (x - y).abs() > epsilon {
            panic!(
                "Values at index {} differ: left = {}, right = {}, difference = {}",
                i,
                x,
                y,
                (x - y).abs()
            );
        }
    }

    true
}

#[test]
// Single DOF
fn test_at_time() {
    // Setup
    let mut otg = Ruckig::<1, ThrowErrorHandler>::new(None, 0.005);
    let mut input = InputParameter::new(None);
    input.current_position = DataArrayOrVec::Stack([0.0]);
    input.target_position = DataArrayOrVec::Stack([1.0]);
    input.max_velocity = DataArrayOrVec::Stack([1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0]);

    let mut traj = Trajectory::new(None);
    let _result = otg.calculate(&input, &mut traj);

    let mut output = OutputParameter::new(None);

    // Call the method you want to test
    let result = otg.update(&input, &mut output);

    // Assertions
    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 3.1748, abs <= 0.000_1);

    let mut new_position = DataArrayOrVec::Stack([0.0; 1]);
    let mut new_velocity = DataArrayOrVec::Stack([0.0; 1]);
    let mut new_acceleration = DataArrayOrVec::Stack([0.0; 1]);
    traj.at_time(
        0.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert_float_eq!(new_position[0], input.current_position[0], abs <= 0.000_1);

    traj.at_time(
        3.1748 / 2.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert_float_eq!(new_position[0], 0.5, abs <= 0.000_1);
}

// Secondary features
#[test]
fn test_secondary() {
    // Setup
    let mut otg = Ruckig::<3, ThrowErrorHandler>::new(None, 0.005);
    let mut input = InputParameter::new(None);
    let mut output = OutputParameter::new(None);

    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1.0, -3.0, 2.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.0, 0.3, 0.0]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    let mut traj = Trajectory::new(None);

    let result = otg.calculate(&input, &mut traj);
    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 4.0, abs <= 0.000_1);

    let result = otg.update(&input, &mut output);

    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 4.0, abs <= 0.000_1);

    let mut new_position = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_velocity = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_acceleration = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_jerk = DataArrayOrVec::Stack([0.0; 3]);

    output.trajectory.at_time(
        0.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert_eq!(new_position, input.current_position);
    assert_eq!(new_velocity, input.current_velocity);
    assert_eq!(new_acceleration, input.current_acceleration);

    let mut new_section: Option<usize> = None;

    output.trajectory.at_time(
        output.trajectory.get_duration(),
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert!(almost_equal_vecs(
        &new_position,
        &input.target_position,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &new_velocity,
        &input.target_velocity,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &new_acceleration,
        &input.target_acceleration,
        0.000_1,
    ));

    output.trajectory.at_time(
        2.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut Some(&mut new_jerk),
        &mut new_section,
    );

    assert!(almost_equal_vecs(
        &new_position,
        &[0.5, -2.6871268303003437, 1.0],
        0.000_1,
    ));
    assert_eq!(new_jerk, DataArrayOrVec::Stack([0.0, 0.0, -1.0]));
    assert_eq!(new_section, Some(0));

    output.trajectory.at_time(
        5.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut Some(&mut new_jerk),
        &mut new_section,
    );
    assert_eq!(new_jerk, DataArrayOrVec::Stack([0.0, 0.0, 0.0]));
    assert_eq!(new_section, Some(1));

    let independent_min_durations = output.trajectory.get_independent_min_durations();
    assert_float_eq!(independent_min_durations[0], 3.1748021039, abs <= 0.000_1);
    assert_float_eq!(independent_min_durations[1], 3.6860977315, abs <= 0.000_1);
    assert_float_eq!(
        independent_min_durations[2],
        output.trajectory.get_duration(),
        abs <= 0.000_1
    );

    let position_extrema = output.trajectory.get_position_extrema();
    assert_float_eq!(position_extrema[0].t_max, 4.0, abs <= 0.000_1);
    assert_float_eq!(position_extrema[0].max, 1.0, abs <= 0.000_1);
    assert_float_eq!(position_extrema[0].t_min, 0.0, abs <= 0.000_1);
    assert_float_eq!(position_extrema[0].min, 0.0, abs <= 0.000_1);

    assert_float_eq!(position_extrema[1].t_max, 0.0, abs <= 0.000_1);
    assert_float_eq!(position_extrema[1].max, -2.0, abs <= 0.000_1);
    assert_float_eq!(position_extrema[1].t_min, 3.2254033308, abs <= 0.000_1);
    assert_float_eq!(position_extrema[1].min, -3.1549193338, abs <= 0.000_1);

    assert_float_eq!(position_extrema[2].t_max, 4.0, abs <= 0.000_1);
    assert_float_eq!(position_extrema[2].max, 2.0, abs <= 0.000_1);
    assert_float_eq!(position_extrema[2].t_min, 0.0, abs <= 0.000_1);
    assert_float_eq!(position_extrema[2].min, 0.0, abs <= 0.000_1);

    let time = output.trajectory.get_first_time_at_position(0, 0.0);
    assert_ne!(time, None);
    assert_float_eq!(time.unwrap(), 0.0, abs <= 0.000_1);

    let time = output.trajectory.get_first_time_at_position(0, 0.5);
    assert_ne!(time, None);
    assert_float_eq!(time.unwrap(), 2.0, abs <= 0.000_1);

    let time = output.trajectory.get_first_time_at_position(0, 1.0);
    assert_ne!(time, None);
    assert_float_eq!(time.unwrap(), 4.0, abs <= 0.000_1);

    let time = output.trajectory.get_first_time_at_position(1, -3.0);
    assert_ne!(time, None);
    assert_float_eq!(time.unwrap(), 2.6004877902, abs <= 0.000_1);

    let time = output.trajectory.get_first_time_at_position(1, -3.1);
    assert_ne!(time, None);
    assert_float_eq!(time.unwrap(), 2.8644154489, abs <= 0.000_1);

    let time = output.trajectory.get_first_time_at_position(2, 0.05);
    assert_ne!(time, None);
    assert_float_eq!(time.unwrap(), 0.6694329501, abs <= 0.000_1);

    let time = output.trajectory.get_first_time_at_position(0, -1.0);
    assert_eq!(time, None);

    let time = output.trajectory.get_first_time_at_position(1, -3.4);
    assert_eq!(time, None);

    let time = output.trajectory.get_first_time_at_position(6, 0.0);
    assert_eq!(time, None);
    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1.0, -3.0, 2.0]);
    input.target_velocity = DataArrayOrVec::Stack([2.0, 0.3, 0.0]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    let result = otg.update(&input, &mut output);

    match result {
        Ok(_) => panic!("Expected an error but got a successful result."),
        Err(e) => {
            let error_message = e.to_string();
            assert!(
                error_message.contains("exceeds its maximum velocity limit"),
                "Unexpected error message: {}",
                error_message
            );
        }
    }
    assert!(!output.new_calculation);

    // Modify input parameters to trigger a new calculation
    input.target_velocity = DataArrayOrVec::Stack([0.2, -0.3, 0.8]);
    let result = otg.update(&input, &mut output);
    assert!(result.is_ok());
    assert!(output.new_calculation);

    input.minimum_duration = Some(12.0);
    let result = otg.update(&input, &mut output);
    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 12.0, abs <= 0.000_1);

    input.current_position = DataArrayOrVec::Stack([1300.0, 0.0, 0.02]);
    input.current_velocity = DataArrayOrVec::Stack([1200.0, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1400.0, 0.0, 0.02]);
    input.target_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([800.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([40000.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([200000.0, 1.0, 1.0]);

    input.minimum_duration = None;

    let result = otg.update(&input, &mut output);

    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 0.167347, abs <= 0.000_1);

    let independent_min_durations = output.trajectory.get_independent_min_durations();
    assert_float_eq!(
        independent_min_durations[0],
        output.trajectory.get_duration(),
        abs <= 0.000_1
    );
    assert_float_eq!(independent_min_durations[1], 0.0, abs <= 0.000_1);
    assert_float_eq!(independent_min_durations[2], 0.0, abs <= 0.000_1);
}

#[test]
fn test_enabled() {
    // Setup
    let mut otg = Ruckig::<3, ThrowErrorHandler>::new(None, 0.005);
    let mut input = InputParameter::new(None);
    let mut output = OutputParameter::new(None);

    input.enabled = DataArrayOrVec::Stack([true, false, false]);
    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.1, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, -0.2]);

    input.target_position = DataArrayOrVec::Stack([1.0, -3.0, 2.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    let result = otg.update(&input, &mut output);

    assert!(result.is_ok());
    assert_float_eq!(
        output.trajectory.get_duration(),
        3.1748021039,
        abs <= 0.000_1
    );

    let mut new_position = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_velocity = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_acceleration = DataArrayOrVec::Stack([0.0; 3]);

    output.trajectory.at_time(
        0.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );

    assert!(almost_equal_vecs(
        &new_position,
        &input.current_position,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &new_velocity,
        &input.current_velocity,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &new_acceleration,
        &input.current_acceleration,
        0.000_1,
    ));

    output.trajectory.at_time(
        output.trajectory.get_duration(),
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert!(almost_equal_vecs(
        &new_position,
        &[input.target_position[0], -1.6825197896, -1.0079368399],
        0.000_1,
    ));

    // Make sure that disabled DoFs overwrite prior blocks
    input.enabled = DataArrayOrVec::Stack([true, true, true]);
    input.current_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.target_position = DataArrayOrVec::Stack([100.0, -3000.0, 2000.0]);
    input.target_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    let _result = otg.update(&input, &mut output);

    input.enabled = DataArrayOrVec::Stack([false, false, true]);
    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.2, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.2, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1.0, -3.0, 2.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.2]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, -0.1]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    let result = otg.update(&input, &mut output);

    assert!(result.is_ok());
    assert_float_eq!(
        output.trajectory.get_duration(),
        3.6578610221,
        abs <= 0.000_1
    );
}

#[test]
fn test_phase_synchronization() {
    // Setup
    let mut otg = Ruckig::<3, ThrowErrorHandler>::new(None, 0.005);
    let mut input = InputParameter::new(None);
    let mut output = OutputParameter::new(None);
    let mut traj = Trajectory::new(None);

    let mut new_position = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_velocity = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_acceleration = DataArrayOrVec::Stack([0.0; 3]);

    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1.0, -3.0, 2.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    input.synchronization = Synchronization::Phase;

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][1].t,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][2].t,
        0.000_1,
    ));

    let result = otg.update(&input, &mut output);

    output.trajectory.at_time(
        1.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 4.0, abs <= 0.000_1);
    assert!(almost_equal_vecs(
        &new_position,
        &[0.0833333333, -2.0833333333, 0.1666666667],
        0.000_1,
    ));

    assert!(almost_equal_vecs(
        &output.trajectory.get_profiles()[0][0].t,
        &output.trajectory.get_profiles()[0][1].t,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &output.trajectory.get_profiles()[0][0].t,
        &output.trajectory.get_profiles()[0][2].t,
        0.000_1,
    ));

    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([10.0, -3.0, 2.0]);

    input.max_velocity = DataArrayOrVec::Stack([10.0, 2.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([10.0, 2.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([10.0, 2.0, 1.0]);

    let result = otg.update(&input, &mut output);

    output.trajectory.at_time(
        1.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );

    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 4.0, abs <= 0.000_1);
    assert!(almost_equal_vecs(
        &new_position,
        &[0.8333333333, -2.0833333333, 0.1666666667],
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &output.trajectory.get_profiles()[0][0].t,
        &output.trajectory.get_profiles()[0][1].t,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &output.trajectory.get_profiles()[0][0].t,
        &output.trajectory.get_profiles()[0][2].t,
        0.000_1,
    ));

    // Test equal start and target state
    input.current_position = DataArrayOrVec::Stack([1.0, -2.0, 3.0]);
    input.target_position = DataArrayOrVec::Stack([1.0, -2.0, 3.0]);

    let result = otg.update(&input, &mut output);
    output.trajectory.at_time(
        0.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );

    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 0.0, abs <= 0.000_1);
    assert!(almost_equal_vecs(&new_position, &[1.0, -2.0, 3.0], 0.000_1));
    assert!(almost_equal_vecs(
        &output.trajectory.get_profiles()[0][0].t,
        &output.trajectory.get_profiles()[0][1].t,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &output.trajectory.get_profiles()[0][0].t,
        &output.trajectory.get_profiles()[0][2].t,
        0.000_1,
    ));

    input.current_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.2, 0.3, 0.4]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    let result = otg.calculate(&input, &mut traj);
    assert!(result.is_ok());
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][1].t,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][2].t,
        0.000_1,
    ));

    input.current_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([0.0, 0.0, 0.01]);
    input.target_velocity = DataArrayOrVec::Stack([0.2, 0.3, 0.4]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_ne!(traj.get_profiles()[0][0].t, traj.get_profiles()[0][1].t);
    assert_ne!(traj.get_profiles()[0][0].t, traj.get_profiles()[0][2].t);

    input.current_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.4, 0.15, 0.2]);
    input.current_acceleration = DataArrayOrVec::Stack([0.8, 0.3, 0.4]);

    input.target_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][1].t,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][2].t,
        0.000_1,
    ));

    input.max_velocity = DataArrayOrVec::Stack([1.0, 0.2, 1.0]);

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_ne!(traj.get_profiles()[0][0].t, traj.get_profiles()[0][1].t);
    assert_ne!(traj.get_profiles()[0][0].t, traj.get_profiles()[0][2].t);

    input.current_position = DataArrayOrVec::Stack([0.0, 0.02, 1.0]);
    input.current_velocity = DataArrayOrVec::Stack([-0.2, 0.15, 0.2]);
    input.current_acceleration = DataArrayOrVec::Stack([-0.4, 0.3, 0.4]);

    input.target_position = DataArrayOrVec::Stack([0.03, 0.0, 0.0]);
    input.target_velocity = DataArrayOrVec::Stack([-0.02, 0.015, 0.02]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.control_interface = ControlInterface::Velocity;

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][1].t,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][2].t,
        0.000_1,
    ));

    input.max_jerk = DataArrayOrVec::Stack([1.0, 0.1, 1.0]);

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][1].t,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][2].t,
        0.000_1,
    ));

    input.target_acceleration = DataArrayOrVec::Stack([0.01, 0.0, 0.0]);

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_ne!(traj.get_profiles()[0][0].t, traj.get_profiles()[0][1].t);
    assert_ne!(traj.get_profiles()[0][0].t, traj.get_profiles()[0][2].t);

    input.current_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
}

#[test]
fn test_discretion() {
    // Setup
    let mut otg = Ruckig::<3, ThrowErrorHandler>::new(None, 0.01);
    let mut input = InputParameter::new(None);
    let mut output = OutputParameter::new(None);
    let mut traj = Trajectory::new(None);

    let mut new_position = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_velocity = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_acceleration = DataArrayOrVec::Stack([0.0; 3]);

    input.current_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1.0, -3.0, 2.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.2, 0.2, 0.2]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([2.0, 2.0, 2.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.8, 2.4, 2.0]);

    input.duration_discretization = DurationDiscretization::Discrete;

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 4.5, abs <= 0.000_1);

    let _result = otg.update(&input, &mut output);
    output.trajectory.at_time(
        4.5,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert!(almost_equal_vecs(&new_position, &[1.0, -3.0, 2.0], 0.000_1));
}

#[test]
fn test_per_dof_setting() {
    let mut otg = Ruckig::<3, ThrowErrorHandler>::new(None, 0.005);
    let mut input = InputParameter::new(None);
    let mut traj = Trajectory::new(None);

    // Test case 1
    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1.0, -3.0, 2.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.0, 0.3, 0.0]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    let result = otg.calculate(&input, &mut traj);
    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 4.0, abs <= 0.000_1);

    let mut new_position = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_velocity = DataArrayOrVec::Stack([0.0; 3]);
    let mut new_acceleration = DataArrayOrVec::Stack([0.0; 3]);

    traj.at_time(
        2.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert!(almost_equal_vecs(
        &new_position,
        &[0.5, -2.6871268303, 1.0],
        0.000_1,
    ));

    input.control_interface = ControlInterface::Velocity;

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 1.095445115, abs <= 0.000_1);

    traj.at_time(
        1.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert!(almost_equal_vecs(
        &new_position,
        &[0.0, -1.8641718534, 0.0],
        0.000_1,
    ));

    input.per_dof_control_interface = Some(DataArrayOrVec::Stack([
        ControlInterface::Position,
        ControlInterface::Velocity,
        ControlInterface::Position,
    ]));

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 4.0, abs <= 0.000_1);

    input.per_dof_synchronization = Some(DataArrayOrVec::Stack([
        Synchronization::Time,
        Synchronization::None,
        Synchronization::Time,
    ]));

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 4.0, abs <= 0.000_1);

    traj.at_time(
        2.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );

    assert!(almost_equal_vecs(
        &new_position,
        &[0.5, -1.5643167673, 1.0],
        0.000_1,
    ));

    input.control_interface = ControlInterface::Position;
    input.per_dof_control_interface = None;
    input.per_dof_synchronization = Some(DataArrayOrVec::Stack([
        Synchronization::None,
        Synchronization::Time,
        Synchronization::Time,
    ]));

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 4.0, abs <= 0.000_1);

    traj.at_time(
        2.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );

    assert!(almost_equal_vecs(
        &new_position,
        &[0.7482143874, -2.6871268303, 1.0],
        0.000_1,
    ));

    let independent_min_durations = traj.get_independent_min_durations();

    traj.at_time(
        independent_min_durations[0],
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );

    assert_float_eq!(new_position[0], input.target_position[0], abs <= 0.000_1);

    traj.at_time(
        independent_min_durations[1],
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );

    assert_float_eq!(new_position[1], -3.0890156397, abs <= 0.000_1);

    traj.at_time(
        independent_min_durations[2],
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );

    assert_float_eq!(new_position[2], input.target_position[2], abs <= 0.000_1);

    input.current_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([35.0, 35.0, 35.0]);
    input.target_velocity = DataArrayOrVec::Stack([125.0, 125.0, 100.0]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([125.0, 125.0, 100.0]);
    input.max_acceleration = DataArrayOrVec::Stack([2000.0, 2000.0, 2000.0]);
    input.max_jerk = DataArrayOrVec::Stack([20000.0, 20000.0, 20000.0]);

    input.per_dof_synchronization = Some(DataArrayOrVec::Stack([
        Synchronization::Time,
        Synchronization::Time,
        Synchronization::None,
    ]));

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 0.4207106781, abs <= 0.000_1);

    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.0, 0.2, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.2, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1.0, -3.0, 2.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.2]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, -0.1]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    input.per_dof_synchronization = Some(DataArrayOrVec::Stack([
        Synchronization::None,
        Synchronization::None,
        Synchronization::Time,
    ]));

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 3.7885667284, abs <= 0.000_1);

    input.per_dof_synchronization = Some(DataArrayOrVec::Stack([
        Synchronization::None,
        Synchronization::Time,
        Synchronization::None,
    ]));

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 3.7885667284, abs <= 0.000_1);

    input.enabled = DataArrayOrVec::Stack([true, false, true]);

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 3.6578610221, abs <= 0.000_1);

    input.current_position = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.2, 0.0, -0.1]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1.0, -0.2, -0.5]);
    input.target_velocity = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);

    input.per_dof_synchronization = Some(DataArrayOrVec::Stack([
        Synchronization::Phase,
        Synchronization::None,
        Synchronization::Phase,
    ]));

    input.enabled = DataArrayOrVec::Stack([true, true, true]);

    let result = otg.calculate(&input, &mut traj);

    assert!(result.is_ok());
    assert_float_eq!(traj.get_duration(), 2.848387279, abs <= 0.000_1);
    assert_ne!(traj.get_profiles()[0][0].t, traj.get_profiles()[0][1].t);
    assert!(almost_equal_vecs(
        &traj.get_profiles()[0][0].t,
        &traj.get_profiles()[0][2].t,
        0.000_1,
    ));
}

#[test]
fn test_dynamic_dofs() {
    let mut otg = Ruckig::<0, ThrowErrorHandler>::new(Some(3), 0.005);
    let mut input = InputParameter::new(Some(3));
    let mut output = OutputParameter::new(Some(3));

    input.current_position = DataArrayOrVec::Heap(vec![0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Heap(vec![0.0, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Heap(vec![0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Heap(vec![1.0, -3.0, 2.0]);
    input.target_velocity = DataArrayOrVec::Heap(vec![0.0, 0.3, 0.0]);
    input.target_acceleration = DataArrayOrVec::Heap(vec![0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Heap(vec![1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Heap(vec![1.0, 1.0, 1.0]);
    input.max_jerk = DataArrayOrVec::Heap(vec![1.0, 1.0, 1.0]);

    let result = otg.update(&input, &mut output);

    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 4.0, abs <= 0.000_1);

    let mut new_position = DataArrayOrVec::Heap(vec![0.0; 3]);
    let mut new_velocity = DataArrayOrVec::Heap(vec![0.0; 3]);
    let mut new_acceleration = DataArrayOrVec::Heap(vec![0.0; 3]);

    output.trajectory.at_time(
        0.0,
        &mut Some(&mut new_position),
        &mut Some(&mut new_velocity),
        &mut Some(&mut new_acceleration),
        &mut None,
        &mut None,
    );
    assert!(almost_equal_vecs(
        &new_position,
        &input.current_position,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &new_velocity,
        &input.current_velocity,
        0.000_1,
    ));
    assert!(almost_equal_vecs(
        &new_acceleration,
        &input.current_acceleration,
        0.000_1,
    ));
}

#[test]
fn test_zero_limits() {
    let mut otg = Ruckig::<3, ThrowErrorHandler>::new(None, 0.005);
    let mut input = InputParameter::new(None);
    let mut output = OutputParameter::new(None);

    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([0.2, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([1.0, -3.0, 0.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.2, 0.0, 0.0]);
    input.target_acceleration = DataArrayOrVec::Stack([0.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 1.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([0.0, 1.0, 0.0]);
    input.max_jerk = DataArrayOrVec::Stack([0.0, 1.0, 0.0]);

    let result = otg.update(&input, &mut output);

    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 5.0, abs <= 0.000_1);

    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([-0.2, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([1.0, 0.0, 0.0]);

    input.target_position = DataArrayOrVec::Stack([0.4, -3.0, 0.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.8, 0.0, 0.0]);
    input.target_acceleration = DataArrayOrVec::Stack([1.0, 0.0, 0.0]);

    input.max_velocity = DataArrayOrVec::Stack([1.0, 200.0, 0.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 200.0, 0.0]);
    input.max_jerk = DataArrayOrVec::Stack([0.0, 200.0, 0.0]);

    let result = otg.update(&input, &mut output);

    match result {
        Ok(_) => panic!("Expected an error but got a successful result."),
        Err(e) => {
            let error_message = e.to_string();
            assert!(
                error_message.contains("zero limits conflict in step 1"),
                "Unexpected error message: {}",
                error_message
            );
        }
    }

    input.target_position = DataArrayOrVec::Stack([0.3, -3.0, 0.0]);
    input.max_velocity = DataArrayOrVec::Stack([1.0, 2.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 2.0, 0.0]);
    input.max_jerk = DataArrayOrVec::Stack([0.0, 2.0, 0.0]);

    let result = otg.update(&input, &mut output);

    match result {
        Ok(_) => panic!("Expected an error but got a successful result."),
        Err(e) => {
            let error_message = e.to_string();
            assert!(
                error_message.contains("zero limits conflict with other"),
                "Unexpected error message: {}",
                error_message
            );
        }
    }

    input.control_interface = ControlInterface::Velocity;
    input.current_position = DataArrayOrVec::Stack([0.0, -2.0, 0.0]);
    input.current_velocity = DataArrayOrVec::Stack([-0.2, 0.0, 0.0]);
    input.current_acceleration = DataArrayOrVec::Stack([1.0, 0.0, 0.2]);
    input.target_position = DataArrayOrVec::Stack([0.4, -3.0, 0.0]);
    input.target_velocity = DataArrayOrVec::Stack([0.9, 0.5, 0.4]);
    input.target_acceleration = DataArrayOrVec::Stack([1.0, 0.0, 0.2]);
    input.max_velocity = DataArrayOrVec::Stack([1.0, 2.0, 1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([1.0, 2.0, 6.0]);
    input.max_jerk = DataArrayOrVec::Stack([0.0, 2.0, 0.0]);

    let result = otg.update(&input, &mut output);

    match result {
        Ok(_) => panic!("Expected an error but got a successful result."),
        Err(e) => {
            let error_message = e.to_string();
            assert!(
                error_message.contains("zero limits conflict with other"),
                "Unexpected error message: {}",
                error_message
            );
        }
    }

    input.max_jerk = DataArrayOrVec::Stack([1.0, 2.0, 0.0]);

    let result = otg.update(&input, &mut output);

    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 2.0, abs <= 0.000_1);

    input.max_jerk = DataArrayOrVec::Stack([0.0, 2.0, 20.0]);

    let result = otg.update(&input, &mut output);

    assert!(result.is_ok());
    assert_float_eq!(output.trajectory.get_duration(), 1.1, abs <= 0.000_1);
}

#[test]
fn test_min_duration() -> Result<(), RuckigError> {
    let mut otg = Ruckig::<1, ThrowErrorHandler>::new(None, 0.01);
    let mut input = InputParameter::new(None);

    input.current_position[0] = 0.0;
    input.current_velocity[0] = 0.0;
    input.current_acceleration[0] = 0.0;

    input.target_position[0] = 1.0;
    input.target_velocity[0] = 1.0;
    input.target_acceleration[0] = 1.0;

    input.max_velocity[0] = 1.0;
    input.max_acceleration[0] = 2.0;
    input.max_jerk[0] = 3.0;

    input.minimum_duration = None;
    input.synchronization = Synchronization::None;
    let mut trajectory = Trajectory::new(None);
    otg.calculate(&input, &mut trajectory)?;

    let duration = trajectory.get_duration();

    let mut trajectory_min_duration = Trajectory::new(None);
    input.minimum_duration = Some(5.0);
    otg.calculate(&input, &mut trajectory_min_duration)?;
    let new_duration = trajectory_min_duration.duration;
    dbg!(duration, new_duration);
    assert!(new_duration > duration);
    assert_float_eq!(new_duration, 5.0, abs <= 0.000_1);

    Ok(())
}

#[test]
fn test_matched_signs_phase_sync() {
    let mut otg = Ruckig::<2, ThrowErrorHandler>::new(None, 0.01);

    let mut input = InputParameter::new(None);
    input.synchronization = Synchronization::Phase;

    // DOF0 will have positive velocity, moving from 0.0 -> 1.0
    // DOF1 will have positive velocity, moving from 0.0 -> 2.0
    input.current_position = daov_stack![0.0, 0.0];
    input.target_position = daov_stack![1.0, 2.0];

    // Start and end at standstill
    input.current_velocity = daov_stack![0.0, 0.0];
    input.target_velocity = daov_stack![0.0, 0.0];

    // Limits
    input.max_velocity = daov_stack![1.0, 1000.0];
    input.max_acceleration = daov_stack![10.0, 1000.0];

    let mut trajectory = Trajectory::new(None);

    let _result = otg
        .calculate(&input, &mut trajectory)
        .expect("This trajectory is solvable.");

    let profiles = trajectory.get_profiles().first().unwrap();
    let dof0_profile = profiles.get(0).unwrap();
    let dof1_profile = profiles.get(1).unwrap();

    assert_eq!(dof0_profile.t, dof1_profile.t);
}

#[test]
fn test_mixed_signs_phase_sync() {
    let mut otg = Ruckig::<2, ThrowErrorHandler>::new(None, 0.01);

    let mut input = InputParameter::new(None);
    input.synchronization = Synchronization::Phase;

    // DOF0 will have negative velocity, moving from 1.0 -> 0.0
    // DOF1 will have positive velocity, moving from 0.0 -> 2.0
    input.current_position = daov_stack![1.0, 0.0];
    input.target_position = daov_stack![0.0, 2.0];

    // Start and end at standstill
    input.current_velocity = daov_stack![0.0, 0.0];
    input.target_velocity = daov_stack![0.0, 0.0];

    // Limits
    input.max_velocity = daov_stack![1.0, 1000.0];
    input.max_acceleration = daov_stack![10.0, 1000.0];

    let mut trajectory = Trajectory::new(None);

    let _result = otg
        .calculate(&input, &mut trajectory)
        .expect("This trajectory is solvable.");

    let profiles = trajectory.get_profiles().first().unwrap();
    let dof0_profile = profiles.get(0).unwrap();
    let dof1_profile = profiles.get(1).unwrap();

    assert_eq!(dof0_profile.t, dof1_profile.t);
}

#[test]
fn test_degenerate_boundary_state() {
    // Regression test (GitHub issue): boundary states lying exactly on the
    // velocity-at-zero-acceleration curve (v0 == a0²/(2·j_max) and
    // vf == af²/(2·j_max)) made two step-1 profile families produce the same
    // degenerate profile with the same direction. The duplicate was not
    // merged, leaving an even profile count and failing the calculation.
    let p0 = 1.1032599505208334;
    let v0 = 0.36337812500000005;
    let a0 = 0.8525;
    let pf = 2.9033375720687795;
    let vf = 0.3477303818980908;
    let af = -0.833942902;

    // The exact input and tiny perturbations around the degeneracy must all solve
    let perturbations: [(f64, f64, f64, f64, f64, f64); 7] = [
        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        (1e-12, 0.0, 0.0, 0.0, 0.0, 0.0),
        (0.0, 1e-12, 0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 1e-12, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0, 1e-12, 0.0),
        (0.0, 0.0, 0.0, 0.0, 0.0, 1e-12),
        (0.0, 0.0, 0.0, 0.0, 0.0, -1e-12),
    ];

    for (i, (dp0, dv0, da0, dpf, dvf, daf)) in perturbations.iter().enumerate() {
        let mut input = InputParameter::<1>::new(None);
        input.synchronization = Synchronization::None;
        input.current_position = DataArrayOrVec::Stack([p0 + dp0]);
        input.current_velocity = DataArrayOrVec::Stack([v0 + dv0]);
        input.current_acceleration = DataArrayOrVec::Stack([a0 + da0]);
        input.target_position = DataArrayOrVec::Stack([pf + dpf]);
        input.target_velocity = DataArrayOrVec::Stack([vf + dvf]);
        input.target_acceleration = DataArrayOrVec::Stack([af + daf]);
        input.max_velocity = DataArrayOrVec::Stack([1.0]);
        input.max_acceleration = DataArrayOrVec::Stack([1.0]);
        input.max_jerk = DataArrayOrVec::Stack([1.0]);

        let mut otg = Ruckig::<1, ThrowErrorHandler>::new(None, 0.01);
        let mut traj = Trajectory::<1>::new(None);
        let result = otg.calculate(&input, &mut traj);
        assert!(result.is_ok(), "perturbation {i} failed: {result:?}");
        assert_float_eq!(traj.get_duration(), 2.313557098, abs <= 1e-6);
    }
}

// Regression test for issue #16: `output.time` must be reset to zero when
// `update()` recalculates the trajectory (e.g. on a mid-flight retarget).
// Otherwise the new trajectory — whose time origin is the current state — is
// sampled at the old accumulated time, causing a discontinuous position jump
// and a premature `Finished`.
#[test]
fn test_time_reset_on_retarget() {
    let dt = 0.01;
    let mut otg = Ruckig::<1, ThrowErrorHandler>::new(None, dt);
    let mut input = InputParameter::<1>::new(None);
    let mut output = OutputParameter::<1>::new(None);

    input.target_position = DataArrayOrVec::Stack([1.0]);
    input.max_velocity = DataArrayOrVec::Stack([1.0]);
    input.max_acceleration = DataArrayOrVec::Stack([2.0]);
    input.max_jerk = DataArrayOrVec::Stack([10.0]);

    // Drive towards the first target for 50 cycles (0.5 s).
    for _ in 0..50 {
        otg.update(&input, &mut output).unwrap();
        output.pass_to_input(&mut input);
    }
    let pos_before = output.new_position[0];

    // Change the target mid-flight -> triggers recalculation inside update().
    input.target_position = DataArrayOrVec::Stack([-1.0]);
    let mut res = otg.update(&input, &mut output).unwrap();

    // The output.time must have been reset for the new trajectory.
    assert_float_eq!(output.time, dt, abs <= 1e-12);
    assert!(output.new_calculation);

    // No discontinuous jump: within one cycle the position may not move faster
    // than max_velocity * dt (= 0.01) by more than a small margin.
    let step = (output.new_position[0] - pos_before).abs();
    assert!(
        step <= 0.02,
        "position jumped {step} in a single cycle (max_velocity * dt = {})",
        1.0 * dt
    );
    output.pass_to_input(&mut input);

    // Run to completion and confirm it does not finish before the trajectory's
    // own duration.
    let mut cycles = 1;
    while res == RuckigResult::Working && cycles < 1000 {
        res = otg.update(&input, &mut output).unwrap();
        output.pass_to_input(&mut input);
        cycles += 1;
    }
    assert_eq!(res, RuckigResult::Finished);
    let elapsed = cycles as f64 * dt;
    assert_float_eq!(elapsed, output.trajectory.get_duration(), abs <= 2.0 * dt);
}

#[test]
fn phase_synchronization_reports_retained_profiles() {
    let mut planner = Ruckig::<2, IgnoreErrorHandler>::new(None, 0.01);
    let mut input = InputParameter::new(None);
    input.synchronization = Synchronization::Phase;
    input.target_position = daov_stack![1.0, 0.4];
    input.max_velocity = daov_stack![0.8, 0.8];
    input.max_acceleration = daov_stack![1.0, 1.0];
    input.max_jerk = daov_stack![2.0, 2.0];
    let mut trajectory = Trajectory::new(None);

    assert_eq!(
        planner.calculate(&input, &mut trajectory).unwrap(),
        RuckigResult::Working
    );
    assert_eq!(trajectory.phase_synchronized_sections(), &[true]);
    input.minimum_duration = Some(4.0);
    assert_eq!(
        planner.calculate(&input, &mut trajectory).unwrap(),
        RuckigResult::Working
    );
    assert_eq!(trajectory.phase_synchronized_sections(), &[false]);
    input.minimum_duration = None;
    input.current_velocity = daov_stack![0.0, 0.3];
    assert_eq!(
        planner.calculate(&input, &mut trajectory).unwrap(),
        RuckigResult::Working
    );
    assert_eq!(trajectory.phase_synchronized_sections(), &[false]);
}

#[test]
fn phase_synchronization_accepts_inputs_collinear_up_to_rounding_errors() {
    let mut planner = Ruckig::<3, IgnoreErrorHandler>::new(None, 0.01);
    let mut input = InputParameter::new(None);
    input.synchronization = Synchronization::Phase;
    input.target_position = daov_stack![1.0, -0.4, 0.25];
    input.current_velocity = daov_stack![0.5, -0.2 * (1.0 + 1e-12), 0.125];
    input.current_acceleration = daov_stack![-0.3, 0.12, -0.075];
    input.max_velocity = daov_stack![1.0, 1.0, 1.0];
    input.max_acceleration = daov_stack![2.0, 2.0, 2.0];
    input.max_jerk = daov_stack![5.0, 5.0, 5.0];
    let mut trajectory = Trajectory::new(None);

    assert_eq!(
        planner.calculate(&input, &mut trajectory).unwrap(),
        RuckigResult::Working
    );
    assert_eq!(trajectory.phase_synchronized_sections(), &[true]);

    input.current_velocity = daov_stack![0.5, -0.2 * (1.0 + 1e-6), 0.125];
    assert_eq!(
        planner.calculate(&input, &mut trajectory).unwrap(),
        RuckigResult::Working
    );
    assert_eq!(trajectory.phase_synchronized_sections(), &[false]);
}

#[test]
fn phase_synchronization_holds_from_states_sampled_on_a_phase_synchronized_trajectory() {
    let mut planner = Ruckig::<3, IgnoreErrorHandler>::new(None, 0.01);
    let mut input = InputParameter::new(None);
    input.synchronization = Synchronization::Phase;
    input.target_position = daov_stack![4.0, -1.3, 0.7];
    input.max_velocity = daov_stack![3.0, 3.0, 3.0];
    input.max_acceleration = daov_stack![1.0, 1.0, 1.0];
    input.max_jerk = daov_stack![50.0, 50.0, 50.0];
    let mut trajectory = Trajectory::new(None);
    planner.calculate(&input, &mut trajectory).unwrap();
    assert_eq!(trajectory.phase_synchronized_sections(), &[true]);

    let mut remaining = Trajectory::new(None);
    for state in trajectory.at_times((1..400).map(|step| step as f64 * 0.01)) {
        input.current_position = state.position;
        input.current_velocity = state.velocity;
        input.current_acceleration = state.acceleration;
        planner.calculate(&input, &mut remaining).unwrap();
        assert_eq!(
            remaining.phase_synchronized_sections(),
            &[true],
            "from the state at {} s",
            state.time
        );
    }
}

#[test]
fn mixed_synchronization_is_not_reported_as_shared_phase() {
    let mut planner = Ruckig::<3, IgnoreErrorHandler>::new(None, 0.01);
    let mut input = InputParameter::new(None);
    input.target_position = daov_stack![1.0, 0.4, 0.2];
    input.max_velocity = daov_stack![0.8, 0.8, 0.8];
    input.max_acceleration = daov_stack![1.0, 1.0, 1.0];
    input.max_jerk = daov_stack![2.0, 2.0, 2.0];
    let mut trajectory = Trajectory::new(None);
    for synchronization in [
        Synchronization::Time,
        Synchronization::TimeIfNecessary,
        Synchronization::None,
    ] {
        input.per_dof_synchronization = Some(DataArrayOrVec::Stack([
            Synchronization::Phase,
            Synchronization::Phase,
            synchronization,
        ]));
        assert_eq!(
            planner.calculate(&input, &mut trajectory).unwrap(),
            RuckigResult::Working
        );
        assert_eq!(trajectory.phase_synchronized_sections(), &[false]);
    }
}
