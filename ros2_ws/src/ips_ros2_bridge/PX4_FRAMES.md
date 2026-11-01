IPS cube pose -> PX4 (ROS 2 / uXRCE-DDS) frame conversion
==========================================================

Implemented in ips_ros2_bridge/frames.py (bridge) and ips_px4_link/convert.py
(link node). Everything below is FRD once the bridge is done with it.

1. What IPS publishes (topic .../ips_track/zenoh/cube_poses, CubePoses.proto)
   Board frame  W : RDF of the calibration board on the floor, metres.
                    x right (along the board rows), y down (along the columns,
                    toward the bottom row), z forward (into the floor).
   Body frame   B : cube centre. +X = RIGHT face, +Y = BACK face, +Z = BOTTOM face.
   position (x,y,z)      cube centre in W
   rotation R (3x3)      body->world:  v_W = R * v_B + t
   orientation (x,y,z,w) same rotation as quaternion, NOTE order x,y,z,w
   velocity (x,y,z)      m/s in W, only with the kf filter
   frame (string)        axis convention ips_track relabelled everything into,
                         from its output_frame.yaml: "RDF" (no-op), "FRD", "FRU".
                         Empty = an old publisher = RDF.
   ips_track applies the same relabelling C to world AND body, R' = C R C^T, so
   the message is self-consistent in whichever convention it names.

2. What PX4 wants (px4_msgs/msg/VehicleOdometry, publish to /fmu/in/vehicle_visual_odometry)
   pose_frame   = POSE_FRAME_NED  (1)
   position     [N, E, D] metres
   q            [w, x, y, z]  rotation body FRD -> reference NED
   velocity_frame = VELOCITY_FRAME_NED (1), velocity [N, E, D] m/s (or NaN)
   timestamp, timestamp_sample in microseconds
   PX4 body frame is FRD: x forward (nose), y right, z down.

3. FRD as ws-ips defines it (and the bridge publishes it, frame id ips_frd)
   World: forward = board -y, right = board +x, down = board +z.
       C (board -> FRD) = [[ 0, -1, 0],
                           [ 1,  0, 0],
                           [ 0,  0, 1]]          proper rotation, Rz(+90 deg)
   Body: the same C relabels the cube: forward = -Y_B (front face),
         right = +X_B (right face), down = +Z_B (bottom face). That IS PX4's
         FRD body, provided the cube is mounted front face to the nose, bottom
         face down.
   NED = FRD with "north" := board -y. No further change. If true north ever
   matters, add one constant yaw once the board heading is measured. PX4 does
   not need it for vision positioning.

4. What the bridge does, per message, from CubePoses.frame
                      position / velocity     quaternion (x, y, z, w)
       FRD            unchanged               unchanged
       FRU            (x, y, -z)              (-x, -y, z, w)
       RDF / empty    (-y, x, z)              (-y, x, z, w)
   FRU is FRD with the vertical axis flipped (left-handed: forward x, right y,
   up z). Flipping one axis is a reflection D = diag(1, 1, -1); R' = D R D is
   still a proper rotation, and its quaternion maps the axis through D and
   reverses the angle, hence (-x, -y, z, w). Only the sign of z changes for
   positions.
   Anything else in `frame`: no derived output, a warning, counted as
   "unknown frame" in the 5 s summary.

5. What ips_to_px4 does (one VehicleOdometry per pose)
   odom.pose_frame   = 1
   odom.position     = [p.x, p.y, p.z]        the FRD pose, unchanged
   odom.q            = [q.w, q.x, q.y, q.z] / |q|   send_orientation (default on);
                       no rotation: the FRD world is NED by convention and
                       the cube body is FRD. [NaN, 0, 0, 0] when off or
                       |q| is 0 / not finite.
   odom.orientation_variance = 0.01 rad^2 each when q is sent, else NaN
   odom.velocity_frame = 1
   odom.velocity     = [v.x, v.y, v.z] of /ips/cube_<id>/velocity when
                       send_velocity (default off) and the sample is < 0.2 s
                       old; else NaN. velocity_variance 0.01 (m/s)^2 or NaN.
   odom.timestamp(_sample) = ROS time at reception, microseconds
   Skipped automatically when alive == false (the bridge publishes no pose).

6. Not done in software here
   The lever arm, the yaw source and the delay are PX4 parameters, set by the
   firmware's boot profile rc.ubicoders_ips whenever it fuses the IPS. See
   section 8.

7. Sanity checks
   - Cube flat on the floor, front face toward board -y (the top row): bridge
     pose q near (0, 0, 0, 1), i.e. R' = I.
   - Lift the cube 1 m: /ips/cube_<id>/pose z decreases by 1 (down is positive).
   - Yaw the cube nose-right seen from above: FRD yaw increases (positive).
   - ips_to_px4 log: "first pose ... FRD (x, y, z) m, forwarded as NED".

8. The PX4 side (what EKF2 does with it)
   Set by PX4-Autopilot/ROMFS/px4fmu_common/init.d/rc.ubicoders_ips when the
   IPS is fused (fusion cases 1 and 3, see ../../../diagram.md sections 4-5
   and ../../../../PX4-Autopilot/notes/ubicoders_ips/README.md):
       EKF2_EV_CTRL   11      bit0 horizontal position, bit1 vertical position,
                              bit3 yaw (bit2 velocity off for now)
       EKF2_HGT_REF   3       vision is the height reference
       EKF2_MAG_TYPE  5       None: magnetometer unused
       EKF2_EV_POS_X/Y/Z  0.0, 0.0, -0.20   lever arm, placeholder
       EKF2_EV_NOISE_MD 1, EKF2_EVP_NOISE 0.05 m, EKF2_EVA_NOISE 0.05 rad
       EKF2_EV_DELAY  5 ms    placeholder
   EKF2 itself is stock.

   pose_frame NED, and why no rotation is needed
     EKF2 accepts an external-vision position in one of two frames. FRD
     (pose_frame 2) means "some local frame with an unknown heading": unless it
     also fuses the EV yaw, EKF2 estimates the rotation between that frame and
     its own and rotates every sample. NED (pose_frame 1) means "already my
     earth frame": EKF2 uses the position as is, once its own yaw is aligned.
     ips_to_px4 sends NED, and makes it true by construction: with the IPS
     fused EKF2 takes its yaw from the same IPS quaternion and nothing else
     (no magnetometer), so EKF2's "north" is the IPS forward axis (board -y),
     the x of ips_frd. Position, height and heading all come from one frame,
     so neither the Jetson nor EKF2 rotates anything.
     Consequence: with the IPS fused but no usable q (send_orientation off, or
     q not finite) EKF2 has no heading source at all, never aligns its yaw,
     and never starts the NED position fusion (ekf2_case stays 0).

   The lever arm, EKF2_EV_POS_*
     The IPS measures the cube centre; EKF2 estimates the FMU (its body origin:
     the IMU, while EKF2_IMU_POS_X/Y/Z keep their stock 0). EKF2_EV_POS_X/Y/Z is
     the cube centre relative to the FMU, in body FRD, metres:
         x  forward (cube ahead of the FMU: positive)
         y  right
         z  down (cube above the FMU: negative)
     On every sample EKF2 subtracts that offset rotated by its current attitude:
         p_FMU = p_cube - R_body->NED * (EV_POS - IMU_POS)
     so the correction stays right while the drone tilts and turns. The
     profile's (0, 0, -0.20) is a placeholder for "20 cm straight above"; on a
     level drone EKF2's z is then the cube's z + 0.20. Measure it
     (../../../../PX4-Autopilot/notes/ubicoders_ips/BENCH.md, Lever arm).

   Yaw from the IPS, magnetometer off
     EKF2 fuses only the yaw of the EV quaternion (getEulerYaw(q)); roll and
     pitch still come from the IMU. With EKF2_MAG_TYPE 5 the magnetometer is
     not used at all: indoors the field is bent by motors, batteries and steel,
     and two yaw sources that disagree would fight. The yaw noise is
     EKF2_EVA_NOISE (0.05 rad, about 3 deg); because EKF2_EV_NOISE_MD is 1 the
     orientation_variance in the message (0.01 rad^2) is ignored. Without the
     IPS fused (case 2), the profile puts the magnetometer back on its stock
     automatic mode and north is magnetic north again.

   What breaks if the cube is mounted rotated
     Everything above assumes the cube's front face points at the nose and its
     bottom face down (section 3, Body). If it is turned on its mount by an
     angle psi about the vertical:
       - ips_q yaw = drone yaw + psi. EKF2 believes the drone points psi away
         from where it really points.
       - The position is still right (it is the cube centre in the IPS world,
         independent of how the cube is turned), and the lever arm is still
         right (it is where the cube centre is, not how it is turned).
       - But EKF2 integrates the accelerometer in the wrong direction, so the
         IMU prediction and the IPS position disagree in direction; EKF2 keeps
         correcting, and the position controller pushes the drone at an angle
         psi from where it wants to go. Small psi: a slow curve; a few tens of
         degrees: the "toilet bowl", a growing spiral around the setpoint;
         90 deg or more: divergence within seconds.
     A cube tilted on its mount (bottom face not down) also bends the yaw
     extracted from q, by an amount that depends on the attitude.
     Bench check: turn the drone 90 deg; the yaw from ips_q and the yaw of
     /fmu/out/vehicle_attitude must agree at every heading. A constant offset
     means a rotated mount. Remedy: remount the cube. A fixed mounting
     rotation in ips_to_px4 (q_sent = q_cube * q_mount^-1) would also work but
     is not implemented.
