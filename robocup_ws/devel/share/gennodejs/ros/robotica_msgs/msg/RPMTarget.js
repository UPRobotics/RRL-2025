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

class RPMTarget {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.mobility_target_rpm = null;
      this.flipper_target_rpm = null;
      this.lower_arm_target_rpm = null;
      this.upper_arm_target_rpm = null;
      this.mobility_axis_value = null;
      this.flipper_axis_value = null;
      this.lower_arm_axis_value = null;
      this.upper_arm_axis_value = null;
    }
    else {
      if (initObj.hasOwnProperty('mobility_target_rpm')) {
        this.mobility_target_rpm = initObj.mobility_target_rpm
      }
      else {
        this.mobility_target_rpm = 0.0;
      }
      if (initObj.hasOwnProperty('flipper_target_rpm')) {
        this.flipper_target_rpm = initObj.flipper_target_rpm
      }
      else {
        this.flipper_target_rpm = 0.0;
      }
      if (initObj.hasOwnProperty('lower_arm_target_rpm')) {
        this.lower_arm_target_rpm = initObj.lower_arm_target_rpm
      }
      else {
        this.lower_arm_target_rpm = 0.0;
      }
      if (initObj.hasOwnProperty('upper_arm_target_rpm')) {
        this.upper_arm_target_rpm = initObj.upper_arm_target_rpm
      }
      else {
        this.upper_arm_target_rpm = 0.0;
      }
      if (initObj.hasOwnProperty('mobility_axis_value')) {
        this.mobility_axis_value = initObj.mobility_axis_value
      }
      else {
        this.mobility_axis_value = 0.0;
      }
      if (initObj.hasOwnProperty('flipper_axis_value')) {
        this.flipper_axis_value = initObj.flipper_axis_value
      }
      else {
        this.flipper_axis_value = 0.0;
      }
      if (initObj.hasOwnProperty('lower_arm_axis_value')) {
        this.lower_arm_axis_value = initObj.lower_arm_axis_value
      }
      else {
        this.lower_arm_axis_value = 0.0;
      }
      if (initObj.hasOwnProperty('upper_arm_axis_value')) {
        this.upper_arm_axis_value = initObj.upper_arm_axis_value
      }
      else {
        this.upper_arm_axis_value = 0.0;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type RPMTarget
    // Serialize message field [mobility_target_rpm]
    bufferOffset = _serializer.float32(obj.mobility_target_rpm, buffer, bufferOffset);
    // Serialize message field [flipper_target_rpm]
    bufferOffset = _serializer.float32(obj.flipper_target_rpm, buffer, bufferOffset);
    // Serialize message field [lower_arm_target_rpm]
    bufferOffset = _serializer.float32(obj.lower_arm_target_rpm, buffer, bufferOffset);
    // Serialize message field [upper_arm_target_rpm]
    bufferOffset = _serializer.float32(obj.upper_arm_target_rpm, buffer, bufferOffset);
    // Serialize message field [mobility_axis_value]
    bufferOffset = _serializer.float32(obj.mobility_axis_value, buffer, bufferOffset);
    // Serialize message field [flipper_axis_value]
    bufferOffset = _serializer.float32(obj.flipper_axis_value, buffer, bufferOffset);
    // Serialize message field [lower_arm_axis_value]
    bufferOffset = _serializer.float32(obj.lower_arm_axis_value, buffer, bufferOffset);
    // Serialize message field [upper_arm_axis_value]
    bufferOffset = _serializer.float32(obj.upper_arm_axis_value, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type RPMTarget
    let len;
    let data = new RPMTarget(null);
    // Deserialize message field [mobility_target_rpm]
    data.mobility_target_rpm = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [flipper_target_rpm]
    data.flipper_target_rpm = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [lower_arm_target_rpm]
    data.lower_arm_target_rpm = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [upper_arm_target_rpm]
    data.upper_arm_target_rpm = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [mobility_axis_value]
    data.mobility_axis_value = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [flipper_axis_value]
    data.flipper_axis_value = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [lower_arm_axis_value]
    data.lower_arm_axis_value = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [upper_arm_axis_value]
    data.upper_arm_axis_value = _deserializer.float32(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    return 32;
  }

  static datatype() {
    // Returns string type for a message object
    return 'robotica_msgs/RPMTarget';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'c9be8add4a9bb1a481abfecee6e5f533';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # RPM targets for different motor groups
    float32 mobility_target_rpm
    float32 flipper_target_rpm
    float32 lower_arm_target_rpm
    float32 upper_arm_target_rpm
    
    # Controller input values (for reference)
    float32 mobility_axis_value
    float32 flipper_axis_value
    float32 lower_arm_axis_value
    float32 upper_arm_axis_value
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new RPMTarget(null);
    if (msg.mobility_target_rpm !== undefined) {
      resolved.mobility_target_rpm = msg.mobility_target_rpm;
    }
    else {
      resolved.mobility_target_rpm = 0.0
    }

    if (msg.flipper_target_rpm !== undefined) {
      resolved.flipper_target_rpm = msg.flipper_target_rpm;
    }
    else {
      resolved.flipper_target_rpm = 0.0
    }

    if (msg.lower_arm_target_rpm !== undefined) {
      resolved.lower_arm_target_rpm = msg.lower_arm_target_rpm;
    }
    else {
      resolved.lower_arm_target_rpm = 0.0
    }

    if (msg.upper_arm_target_rpm !== undefined) {
      resolved.upper_arm_target_rpm = msg.upper_arm_target_rpm;
    }
    else {
      resolved.upper_arm_target_rpm = 0.0
    }

    if (msg.mobility_axis_value !== undefined) {
      resolved.mobility_axis_value = msg.mobility_axis_value;
    }
    else {
      resolved.mobility_axis_value = 0.0
    }

    if (msg.flipper_axis_value !== undefined) {
      resolved.flipper_axis_value = msg.flipper_axis_value;
    }
    else {
      resolved.flipper_axis_value = 0.0
    }

    if (msg.lower_arm_axis_value !== undefined) {
      resolved.lower_arm_axis_value = msg.lower_arm_axis_value;
    }
    else {
      resolved.lower_arm_axis_value = 0.0
    }

    if (msg.upper_arm_axis_value !== undefined) {
      resolved.upper_arm_axis_value = msg.upper_arm_axis_value;
    }
    else {
      resolved.upper_arm_axis_value = 0.0
    }

    return resolved;
    }
};

module.exports = RPMTarget;
