// Auto-generated. Do not edit!

// (in-package robotica_msgs.msg)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;

//-----------------------------------------------------------

class MotorControlModes {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.motor_control_modes = null;
      this.stamp = null;
    }
    else {
      if (initObj.hasOwnProperty('motor_control_modes')) {
        this.motor_control_modes = initObj.motor_control_modes
      }
      else {
        this.motor_control_modes = [];
      }
      if (initObj.hasOwnProperty('stamp')) {
        this.stamp = initObj.stamp
      }
      else {
        this.stamp = {secs: 0, nsecs: 0};
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type MotorControlModes
    // Serialize message field [motor_control_modes]
    bufferOffset = _arraySerializer.uint8(obj.motor_control_modes, buffer, bufferOffset, null);
    // Serialize message field [stamp]
    bufferOffset = _serializer.time(obj.stamp, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type MotorControlModes
    let len;
    let data = new MotorControlModes(null);
    // Deserialize message field [motor_control_modes]
    data.motor_control_modes = _arrayDeserializer.uint8(buffer, bufferOffset, null)
    // Deserialize message field [stamp]
    data.stamp = _deserializer.time(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += object.motor_control_modes.length;
    return length + 12;
  }

  static datatype() {
    // Returns string type for a message object
    return 'robotica_msgs/MotorControlModes';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'ac0db9b2e791457b4d2e05d0ab20b89c';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # Motor Control Modes Message
    # Contains the control mode (RPM or duty cycle) for each motor
    
    # Control mode constants
    uint8 RPM_MODE = 0
    uint8 DUTY_CYCLE_MODE = 1
    
    # Array of control modes for each motor (0 = RPM, 1 = duty cycle)
    uint8[] motor_control_modes
    
    # Timestamp
    time stamp
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new MotorControlModes(null);
    if (msg.motor_control_modes !== undefined) {
      resolved.motor_control_modes = msg.motor_control_modes;
    }
    else {
      resolved.motor_control_modes = []
    }

    if (msg.stamp !== undefined) {
      resolved.stamp = msg.stamp;
    }
    else {
      resolved.stamp = {secs: 0, nsecs: 0}
    }

    return resolved;
    }
};

// Constants for message
MotorControlModes.Constants = {
  RPM_MODE: 0,
  DUTY_CYCLE_MODE: 1,
}

module.exports = MotorControlModes;
