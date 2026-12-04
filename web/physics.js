const GRAVITY = 9.81;
const GROUND_HEIGHT = 0.38;
const MAX_ALTITUDE = 10;
const MAX_HORIZONTAL_SPEED = 8;
const MAX_HORIZONTAL_ACCELERATION = 5;

const clamp = (value, minimum, maximum) =>
  Math.min(maximum, Math.max(minimum, value));

export class DronePhysics {
  constructor() {
    this.reset();
  }

  reset() {
    this.position = { x: 0, y: GROUND_HEIGHT, z: 0 };
    this.velocity = { x: 0, y: 0, z: 0 };
    this.yaw = 0;
    this.yawRate = 0;
    this.pitch = 0;
    this.roll = 0;
  }

  step(input, deltaSeconds) {
    const dt = clamp(Number(deltaSeconds) || 0, 0, 0.05);
    if (dt === 0) return this.snapshot();

    const valid = input?.valid === true;
    const rollCommand = valid ? clamp(input.left_right, -1, 1) : 0;
    const pitchCommand = valid ? clamp(input.forward_backward, -1, 1) : 0;
    const yawCommand = valid ? clamp(input.yaw_rate, -1, 1) : 0;
    const throttle = valid ? clamp(input.altitude, 0, 1) : 0;

    const sinYaw = Math.sin(this.yaw);
    const cosYaw = Math.cos(this.yaw);
    const forward = pitchCommand * MAX_HORIZONTAL_ACCELERATION;
    const right = rollCommand * MAX_HORIZONTAL_ACCELERATION;
    this.velocity.x += (right * cosYaw - forward * sinYaw) * dt;
    this.velocity.z += (-right * sinYaw - forward * cosYaw) * dt;

    const horizontalDamping = Math.exp(-(valid ? 1.1 : 2.4) * dt);
    this.velocity.x *= horizontalDamping;
    this.velocity.z *= horizontalDamping;
    const horizontalSpeed = Math.hypot(this.velocity.x, this.velocity.z);
    if (horizontalSpeed > MAX_HORIZONTAL_SPEED) {
      const factor = MAX_HORIZONTAL_SPEED / horizontalSpeed;
      this.velocity.x *= factor;
      this.velocity.z *= factor;
    }

    this.position.x += this.velocity.x * dt;
    this.position.z += this.velocity.z * dt;
    for (const axis of ["x", "z"]) {
      if (Math.abs(this.position[axis]) > 90) {
        this.position[axis] = clamp(this.position[axis], -90, 90);
        this.velocity[axis] = 0;
      }
    }

    const targetAltitude = GROUND_HEIGHT + throttle * (MAX_ALTITUDE - GROUND_HEIGHT);
    const altitudeError = targetAltitude - this.position.y;
    const liftAcceleration = clamp(
      GRAVITY + altitudeError * 3.2 - this.velocity.y * 3.4,
      0,
      18,
    );
    this.velocity.y += (liftAcceleration - GRAVITY) * dt;
    this.position.y += this.velocity.y * dt;
    if (this.position.y <= GROUND_HEIGHT) {
      this.position.y = GROUND_HEIGHT;
      this.velocity.y = Math.max(0, this.velocity.y);
    }
    if (this.position.y >= MAX_ALTITUDE) {
      this.position.y = MAX_ALTITUDE;
      this.velocity.y = Math.min(0, this.velocity.y);
    }

    const targetYawRate = yawCommand * 1.25;
    this.yawRate += (targetYawRate - this.yawRate) * (1 - Math.exp(-4 * dt));
    this.yaw += this.yawRate * dt;

    const targetRoll = valid ? -rollCommand * 0.24 : 0;
    const targetPitch = valid ? -pitchCommand * 0.24 : 0;
    const attitudeResponse = 1 - Math.exp(-5 * dt);
    this.roll += (targetRoll - this.roll) * attitudeResponse;
    this.pitch += (targetPitch - this.pitch) * attitudeResponse;

    return this.snapshot();
  }

  snapshot() {
    return {
      position: { ...this.position },
      velocity: { ...this.velocity },
      altitude: Math.max(0, this.position.y - GROUND_HEIGHT),
      yaw: this.yaw,
      yawRate: this.yawRate,
      pitch: this.pitch,
      roll: this.roll,
      horizontalSpeed: Math.hypot(this.velocity.x, this.velocity.z),
    };
  }
}
