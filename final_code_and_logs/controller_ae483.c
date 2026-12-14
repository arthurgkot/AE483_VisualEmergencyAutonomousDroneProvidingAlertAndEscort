#include "controller_ae483.h"
#include "stabilizer_types.h"
#include "power_distribution.h"
#include "log.h"
#include "param.h"
#include "num.h"
#include "math3d.h"

// Sensor measurements
// - tof (from the z ranger on the flow deck)
static uint16_t tof_count = 0;
static float n_x = 0.0f;
static float n_y = 0.0f;
static float r = 0.0f;
static float a_z = 0.0f;
// static float k_flow  = 4.09255568f;
static float g = 9.81f;
// static float p_z_eq = 0.5f;
// static float n_x_err = 0.0f;
// static float n_y_err = 0.0f;
// static float r_err = 0.0f;
static float p_x_mocap = 0.0f;
static float p_y_mocap = 0.0f;
static float p_z_mocap = 0.0f;
static float psi_mocap = 0.0f;
static float theta_mocap = 0.0f;
static float phi_mocap = 0.0f;
static float tof_distance = 0.0f;
// - flow (from the optical flow sensor on the flow deck)
static uint16_t flow_count = 0;
static float flow_dpixelx = 0.0f;
static float flow_dpixely = 0.0f;

// Parameters
static bool use_observer = false;
static bool reset_observer = false;
static bool gains_are_set = false;

// State
// comment
static float p_x = 0.0f;
static float p_y = 0.0f;
static float p_z = 0.0f;
static float psi = 0.0f;
static float theta = 0.0f;
static float phi = 0.0f;
static float v_x = 0.0f;
static float v_y = 0.0f;
static float v_z = 0.0f;
static float w_x = 0.0f;
static float w_y = 0.0f;
static float w_z = 0.0f;

// Input
static float tau_x = 0.0f;
static float tau_y = 0.0f;
static float tau_z = 0.0f;
static float f_z = 0.0f;

// Desired position
static float p_x_des = 0.0f;
static float p_y_des = 0.0f;
static float p_z_des = 0.0f;

// Motor power command
static uint16_t m_1 = 0;
static uint16_t m_2 = 0;
static uint16_t m_3 = 0;
static uint16_t m_4 = 0;

// Gains (these are set by flight.py - do not edit the values here)
static float eq_tau_x_cmd = 0.0f;
static float k_tau_x_cmd_p_y = 0.0f;
static float k_tau_x_cmd_phi = 0.0f;
static float k_tau_x_cmd_v_y = 0.0f;
static float k_tau_x_cmd_w_x = 0.0f;
static float k_tau_x_cmd_tau_x = 0.0f;
static float k_tau_x_cmd_e_y = 0.0f;
static float eq_tau_y_cmd = 0.0f;
static float k_tau_y_cmd_p_x = 0.0f;
static float k_tau_y_cmd_theta = 0.0f;
static float k_tau_y_cmd_v_x = 0.0f;
static float k_tau_y_cmd_w_y = 0.0f;
static float k_tau_y_cmd_tau_y = 0.0f;
static float k_tau_y_cmd_e_x = 0.0f;
static float eq_tau_z = 0.0f;
static float k_tau_z_psi = 0.0f;
static float k_tau_z_w_z = 0.0f;
static float eq_f_z = 0.0f;
static float k_f_z_p_z = 0.0f;
static float k_f_z_v_z = 0.0f;
static float k_f_z_e_z = 0.0f;

// For time delay
static float tau_x_cmd = 0.0f; // tau_x command
static float tau_y_cmd = 0.0f; // tau_y command
static float w_x_old = 0.0f; // value of w_x from previous step
static float w_y_old = 0.0f; // value of w_y from previous step
static float J_x = 4.68e-05;
static float J_y = 4.69e-05;
static float dt = 0.002f;

// for integral action
static float e_x = 0.0f;
static float e_y = 0.0f;
static float e_z = 0.0f;

// for difference in observer
static float p_x_ = 0.0f;
static float p_y_ = 0.0f;
static float p_z_ = 0.0f;
static float psi_ = 0.0f;
static float theta_ = 0.0f;
static float phi_ = 0.0f;
static float corr0 = 0.0f;
static float corr1 = 0.0f;
static float corr2 = 0.0f;
static float corr3 = 0.0f;
static float corr4 = 0.0f;
static float corr5 = 0.0f;
static float corr6 = 0.0f;
static float corr7 = 0.0f;
static float corr8 = 0.0f;


void ae483UpdateWithTOF(tofMeasurement_t *tof)
{
  tof_distance = tof->distance;
  tof_count++;
}

void ae483UpdateWithFlow(flowMeasurement_t *flow)
{
  flow_dpixelx = flow->dpixelx;
  flow_dpixely = flow->dpixely;
  flow_count++;
}

void ae483UpdateWithDistance(distanceMeasurement_t *meas)
{
  // If you have a loco positioning deck, this function will be called
  // each time a distance measurement is available. You will have to write
  // code to handle these measurements. These data are available:
  //
  //  meas->anchorId  uint8_t   id of anchor with respect to which distance was measured
  //  meas->x         float     x position of this anchor
  //  meas->y         float     y position of this anchor
  //  meas->z         float     z position of this anchor
  //  meas->distance  float     the measured distance
}

void ae483UpdateWithPosition(positionMeasurement_t *meas)
{
  // This function will be called each time you send an external position
  // measurement (x, y, z) from the client, e.g., from a motion capture system.
  // You will have to write code to handle these measurements. These data are
  // available:
  //
  //  meas->x         float     x component of external position measurement
  //  meas->y         float     y component of external position measurement
  //  meas->z         float     z component of external position measurement
}

void ae483UpdateWithPose(poseMeasurement_t *meas)
{
  // This function will be called each time you send an external "pose" measurement
  // (position as x, y, z and orientation as quaternion) from the client, e.g., from
  // a motion capture system. You will have to write code to handle these measurements.
  // These data are available:
  //
  //  meas->x         float     x component of external position measurement
  //  meas->y         float     y component of external position measurement
  //  meas->z         float     z component of external position measurement
  //  meas->quat.x    float     x component of quaternion from external orientation measurement
  //  meas->quat.y    float     y component of quaternion from external orientation measurement
  //  meas->quat.z    float     z component of quaternion from external orientation measurement
  //  meas->quat.w    float     w component of quaternion from external orientation measurement
  // Position
  p_x_mocap = meas->x;
  p_y_mocap = meas->y;
  p_z_mocap = meas->z;
  // Orientation
  // - create quaternion from its parts
  struct quat q_mocap = mkquat(meas->quat.x, meas->quat.y, meas->quat.z, meas->quat.w);
  // - convert quaternion to Euler angles (roll, pitch, yaw)
  struct vec rpy_mocap = quat2rpy(q_mocap);
  // - extract angles
  psi_mocap = rpy_mocap.z;
  theta_mocap = rpy_mocap.y;
  phi_mocap = rpy_mocap.x;
}

void ae483UpdateWithData(const struct AE483Data* data)
{
  // This function will be called each time AE483-specific data are sent
  // from the client to the drone. You will have to write code to handle
  // these data. For the example AE483Data struct, these data are:
  //
  //  data->x         float
  //  data->y         float
  //  data->z         float
  //
  // Exactly what "x", "y", and "z" mean in this context is up to you.
}


void controllerAE483Init(void)
{
  // Do nothing
}

bool controllerAE483Test(void)
{
  // Do nothing (test is always passed)
  return true;
}

void controllerAE483(control_t *control,
                     const setpoint_t *setpoint,
                     const sensorData_t *sensors,
                     const state_t *state,
                     const stabilizerStep_t stabilizerStep)
{
  // Make sure this function only runs at 500 Hz
  if (!RATE_DO_EXECUTE(ATTITUDE_RATE, stabilizerStep)) {
    return;
  }

  // Desired position
  p_x_des = setpoint->position.x;
  p_y_des = setpoint->position.y;
  p_z_des = setpoint->position.z;

  // Measurements
  w_x = radians(sensors->gyro.x);
  w_y = radians(sensors->gyro.y);
  w_z = radians(sensors->gyro.z);
  a_z = g * sensors->acc.z;
  // n_x = flow_dpixelx;
  // n_y = flow_dpixely;
  // r = tof_distance;


  // Torques by finite difference
  tau_x = J_x * (w_x - w_x_old) / dt;
  tau_y = J_y * (w_y - w_y_old) / dt;
  w_x_old = w_x;
  w_y_old = w_y;

  if (reset_observer) {
    p_x = 0.0f;
    p_y = 0.0f;
    p_z = 0.0f;
    psi = 0.0f;
    theta = 0.0f;
    phi = 0.0f;
    v_x = 0.0f;
    v_y = 0.0f;
    v_z = 0.0f;
    p_x_ = 0.0f;
    p_y_ = 0.0f;
    p_z_ = 0.0f;
    psi_ = 0.0f;
    theta_ = 0.0f;
    phi_ = 0.0f;
    reset_observer = false;
  }

  // State estimates
  if (!gains_are_set) {
    // Do not update the state estimates (either with the default or
    // the custom observer) until after gains are set, a process that
    // can take several seconds.
  
  } else if (use_observer) {
    p_x_ = p_x_mocap - p_x_;
    p_y_ = p_y_mocap - p_y_;
    p_z = p_z_mocap - p_z_;
    psi_ = psi_mocap - psi_;
    theta_ = theta_mocap - theta_;
    phi_ = phi_mocap - phi_;
    // Compute each element of:
    // 
    //   C x + D u - y
    // 
    // FIXME: your code goes here
    // n_x_err = k_flow*(v_x/p_z_eq - w_y) - n_x; 
    // n_y_err = k_flow*(v_y/p_z_eq + w_x) - n_y; 
    // r_err = p_z - r; 
    corr0 = 19.883585f*(p_x - p_x_mocap) + 0.077190f*(theta - theta_mocap);
    corr1 = 36.069019f*(p_y - p_y_mocap) - 0.070218f*(phi - phi_mocap);
    corr2 = 21.230874f*(p_z - p_z_mocap);
    corr3 = 122.833333f*(psi - psi_mocap);
    corr4 = 4.341963f*(p_x - p_x_mocap) + 106.265090f*(theta - theta_mocap);
    corr5 = -15.799047f*(p_y - p_y_mocap) + 101.661211f*(phi - phi_mocap);
    corr6 = 99.846055f*(p_x - p_x_mocap) + 9.737472f*(theta - theta_mocap);
    corr7 = 201.041747f*(p_y - p_y_mocap) - 9.671139f*(phi - phi_mocap);
    corr8 = 204.250000f*(p_z - p_z_mocap);
    // Update estimates
    // FIXME: your code goes here
    // p_x += dt * (v_x);
    // p_y += dt * (v_y);
    // p_z += dt * (v_z - 20.617044f*r_err);
    // psi += dt * (w_z);
    // theta += dt * (w_y - 0.023219f*n_x_err);
    // phi += dt * (w_x - (-0.016166f*n_y_err));
    // v_x += dt * (g*theta - 0.278134f*n_x_err);
    // v_y += dt * (-g*phi - 0.256783f*n_y_err);
    // v_z += dt * (a_z - g - 80.5f*r_err);
    p_x += dt * (v_x - corr0);
    p_y += dt * (v_y - corr1);
    p_z += dt * (v_z - corr2);
    psi += dt * (w_z - corr3);
    theta += dt * (w_y - corr4);
    phi += dt * (w_x - corr5);
    v_x += dt * (g*theta - corr6);
    v_y += dt * (-g*phi - corr7);
    v_z += dt * (a_z - g - corr8);


  } else {
    p_x = state->position.x;
    p_y = state->position.y;
    p_z = state->position.z;
    psi = radians(state->attitude.yaw);
    theta = - radians(state->attitude.pitch);
    phi = radians(state->attitude.roll);
    v_x = state->velocity.x*cosf(psi)*cosf(theta) + state->velocity.y*sinf(psi)*cosf(theta) - state->velocity.z*sinf(theta);
    v_y = state->velocity.x*(sinf(phi)*sinf(theta)*cosf(psi) - sinf(psi)*cosf(phi)) + state->velocity.y*(sinf(phi)*sinf(psi)*sinf(theta) + cosf(phi)*cosf(psi)) + state->velocity.z*sinf(phi)*cosf(theta);
    v_z = state->velocity.x*(sinf(phi)*sinf(psi) + sinf(theta)*cosf(phi)*cosf(psi)) + state->velocity.y*(-sinf(phi)*cosf(psi) + sinf(psi)*sinf(theta)*cosf(phi)) + state->velocity.z*cosf(phi)*cosf(theta);
  }

  if (setpoint->mode.z == modeDisable) {
    // If there is no desired position, then all
    // motor power commands should be zero

    m_1 = 0;
    m_2 = 0;
    m_3 = 0;
    m_4 = 0;
  } else {
    // Otherwise, motor power commands should be
    // chosen by the controller
    // Estimate e_x, e_y, e_z by forward euler
    e_x += dt*(p_x - p_x_des);
    e_y += dt*(p_y - p_y_des);
    e_z += dt*(p_z - p_z_des);
    // FIXME (CONTROLLER GOES HERE)
    tau_x_cmd = eq_tau_x_cmd - (k_tau_x_cmd_p_y * (p_y - p_y_des) + k_tau_x_cmd_phi * phi + k_tau_x_cmd_v_y * v_y + k_tau_x_cmd_w_x * w_x + k_tau_x_cmd_tau_x * tau_x + k_tau_x_cmd_e_y * e_y);
    tau_y_cmd = eq_tau_y_cmd - (k_tau_y_cmd_p_x * (p_x - p_x_des) + k_tau_y_cmd_theta * theta + k_tau_y_cmd_v_x * v_x + k_tau_y_cmd_w_y * w_y + k_tau_y_cmd_tau_y * tau_y + k_tau_y_cmd_e_x * e_x);
    tau_z = eq_tau_z - (k_tau_z_psi * psi + k_tau_z_w_z * w_z);
    f_z = eq_f_z - (k_f_z_p_z * (p_z - p_z_des) + k_f_z_v_z * v_z + k_f_z_e_z * e_z);    
    m_1 = limitUint16( -5065856.1f * tau_x_cmd -5065856.1f * tau_y_cmd -204918032.8f * tau_z + 177305.0f * f_z );
    m_2 = limitUint16( -5065856.1f * tau_x_cmd + 5065856.1f * tau_y_cmd + 204918032.8f * tau_z + 177305.0f * f_z );
    m_3 = limitUint16( 5065856.1f * tau_x_cmd + 5065856.1f * tau_y_cmd -204918032.8f * tau_z + 177305.0f * f_z );
    m_4 = limitUint16( 5065856.1f * tau_x_cmd -5065856.1f * tau_y_cmd + 204918032.8f * tau_z + 177305.0f * f_z );  
  }
  
  // Do not spin the motors unless the gains have been sent by flight.py.
  // Without this, a drone that never received its gains would try to fly
  // with all gains equal to zero, which would end badly.
  if (!gains_are_set) {
    m_1 = 0;
    m_2 = 0;
    m_3 = 0;
    m_4 = 0;
  }

  // Apply motor power commands
  control->m1 = m_1;
  control->m2 = m_2;
  control->m3 = m_3;
  control->m4 = m_4;

}

//              1234567890123456789012345 <-- max total length
//              group   .name
LOG_GROUP_START(ae483log)
LOG_ADD(LOG_UINT16,      num_tof,                &tof_count)
LOG_ADD(LOG_UINT16,      num_flow,               &flow_count)
LOG_ADD(LOG_FLOAT,       p_x,                    &p_x)
LOG_ADD(LOG_FLOAT,       p_y,                    &p_y)
LOG_ADD(LOG_FLOAT,       p_z,                    &p_z)
LOG_ADD(LOG_FLOAT,       psi,                    &psi)
LOG_ADD(LOG_FLOAT,       theta,                  &theta)
LOG_ADD(LOG_FLOAT,       phi,                    &phi)
LOG_ADD(LOG_FLOAT,       v_x,                    &v_x)
LOG_ADD(LOG_FLOAT,       v_y,                    &v_y)
LOG_ADD(LOG_FLOAT,       v_z,                    &v_z)
LOG_ADD(LOG_FLOAT,       w_x,                    &w_x)
LOG_ADD(LOG_FLOAT,       w_y,                    &w_y)
LOG_ADD(LOG_FLOAT,       w_z,                    &w_z)
LOG_ADD(LOG_FLOAT,       p_x_des,                &p_x_des)
LOG_ADD(LOG_FLOAT,       p_y_des,                &p_y_des)
LOG_ADD(LOG_FLOAT,       p_z_des,                &p_z_des)
LOG_ADD(LOG_FLOAT,       tau_x,                  &tau_x)
LOG_ADD(LOG_FLOAT,       tau_y,                  &tau_y)
LOG_ADD(LOG_FLOAT,       tau_z,                  &tau_z)
LOG_ADD(LOG_FLOAT,       f_z,                    &f_z)
LOG_ADD(LOG_UINT16,      m_1,                    &m_1)
LOG_ADD(LOG_UINT16,      m_2,                    &m_2)
LOG_ADD(LOG_UINT16,      m_3,                    &m_3)
LOG_ADD(LOG_UINT16,      m_4,                    &m_4)
LOG_ADD(LOG_UINT16,      tau_x_cmd,              &tau_x_cmd)
LOG_ADD(LOG_UINT16,      tau_y_cmd,              &tau_y_cmd)
LOG_ADD(LOG_FLOAT,       e_x,                    &e_x)
LOG_ADD(LOG_FLOAT,       e_y,                    &e_y)
LOG_ADD(LOG_FLOAT,       e_z,                    &e_z)
LOG_ADD(LOG_FLOAT,       n_x,                    &n_x)
LOG_ADD(LOG_FLOAT,       n_y,                    &n_y)
LOG_ADD(LOG_FLOAT,       r,                        &r)
LOG_ADD(LOG_FLOAT,       a_z,                    &a_z)
LOG_ADD(LOG_FLOAT,       p_x_mocap,              &p_x_mocap)
LOG_ADD(LOG_FLOAT,       p_y_mocap,              &p_y_mocap)
LOG_ADD(LOG_FLOAT,       p_z_mocap,              &p_z_mocap)
LOG_ADD(LOG_FLOAT,       psi_mocap,              &psi_mocap)
LOG_ADD(LOG_FLOAT,       theta_mocap,            &theta_mocap)
LOG_ADD(LOG_FLOAT,       phi_mocap,              &phi_mocap)
LOG_GROUP_STOP(ae483log)

//                1234567890123456789012345 <-- max total length
//                group   .name
PARAM_GROUP_START(ae483par)
PARAM_ADD(PARAM_UINT8,     use_observer,            &use_observer)
PARAM_ADD(PARAM_UINT8,     reset_observer,          &reset_observer)
PARAM_ADD(PARAM_UINT8,     gains_are_set,           &gains_are_set)
PARAM_GROUP_STOP(ae483par)

//                1234567890123456789012345 <-- max total length
//                group .name
PARAM_GROUP_START(ae483g)
PARAM_ADD(PARAM_FLOAT,   eq_tau_x_cmd,            &eq_tau_x_cmd)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_p_y,         &k_tau_x_cmd_p_y)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_phi,         &k_tau_x_cmd_phi)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_v_y,         &k_tau_x_cmd_v_y)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_w_x,         &k_tau_x_cmd_w_x)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_tau_x,       &k_tau_x_cmd_tau_x)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_e_y,         &k_tau_x_cmd_e_y)
PARAM_ADD(PARAM_FLOAT,   eq_tau_y_cmd,            &eq_tau_y_cmd)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_p_x,         &k_tau_y_cmd_p_x)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_theta,       &k_tau_y_cmd_theta)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_v_x,         &k_tau_y_cmd_v_x)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_w_y,         &k_tau_y_cmd_w_y)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_tau_y,       &k_tau_y_cmd_tau_y)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_e_x,         &k_tau_y_cmd_e_x)
PARAM_ADD(PARAM_FLOAT,   eq_tau_z,                &eq_tau_z)
PARAM_ADD(PARAM_FLOAT,   k_tau_z_psi,             &k_tau_z_psi)
PARAM_ADD(PARAM_FLOAT,   k_tau_z_w_z,             &k_tau_z_w_z)
PARAM_ADD(PARAM_FLOAT,   eq_f_z,                  &eq_f_z)
PARAM_ADD(PARAM_FLOAT,   k_f_z_p_z,               &k_f_z_p_z)
PARAM_ADD(PARAM_FLOAT,   k_f_z_v_z,               &k_f_z_v_z)
PARAM_ADD(PARAM_FLOAT,   k_f_z_e_z,               &k_f_z_e_z)
PARAM_GROUP_STOP(ae483g)
