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

class RPMLimits {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.mobility_max_rpm = null;
      this.flipper_max_rpm = null;
      this.lower_arm_max_rpm = null;
      this.upper_arm_max_rpm = null;
    }
    else {
      if (initObj.hasOwnProperty('mobility_max_rpm')) {
        this.mobility_max_rpm = initObj.mobility_max_rpm
      }
      else {
        this.mobility_max_rpm = 0.0;
      }
      if (initObj.hasOwnProperty('flipper_max_rpm')) {
        this.flipper_max_rpm = initObj.flipper_max_rpm
      }
      else {
        this.flipper_max_rpm = 0.0;
      }
      if (initObj.hasOwnProperty('lower_arm_max_rpm')) {
        this.lower_arm_max_rpm = initObj.lower_arm_max_rpm
      }
      else {
        this.lower_arm_max_rpm = 0.0;
      }
      if (initObj.hasOwnProperty('upper_arm_max_rpm')) {
        this.upper_arm_max_rpm = initObj.upper_arm_max_rpm
      }
      else {
        this.upper_arm_max_rpm = 0.0;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type RPMLimits
    // Serialize message field [mobility_max_rpm]
    bufferOffset = _serializer.float32(obj.mobility_max_rpm, buffer, bufferOffset);
    // Serialize message field [flipper_max_rpm]
    bufferOffset = _serializer.float32(obj.flipper_max_rpm, buffer, bufferOffset);
    // Serialize message field [lower_arm_max_rpm]
    bufferOffset = _serializer.float32(obj.lower_arm_max_rpm, buffer, bufferOffset);
    // Serialize message field [upper_arm_max_rpm]
    bufferOffset = _serializer.float32(obj.upper_arm_max_rpm, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type RPMLimits
    let len;
    let data = new RPMLimits(null);
    // Deserialize message field [mobility_max_rpm]
    data.mobility_max_rpm = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [flipper_max_rpm]
    data.flipper_max_rpm = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [lower_arm_max_rpm]
    data.lower_arm_max_rpm = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [upper_arm_max_rpm]
    data.upper_arm_max_rpm = _deserializer.float32(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    return 16;
  }

  static datatype() {
    // Returns string type for a message object
    return 'robotica_msgs/RPMLimits';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '19b0fd6ff70537dd14f005570225bef3';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # RPM limits for different motor groups
    float32 mobility_max_rpm
    float32 flipper_max_rpm
    float32 lower_arm_max_rpm
    float32 upper_arm_max_rpm
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new RPMLimits(null);
    if (msg.mobility_max_rpm !== undefined) {
      resolved.mobility_max_rpm = msg.mobility_max_rpm;
    }
    else {
      resolved.mobility_max_rpm = 0.0
    }

    if (msg.flipper_max_rpm !== undefined) {
      resolved.flipper_max_rpm = msg.flipper_max_rpm;
    }
    else {
      resolved.flipper_max_rpm = 0.0
    }

    if (msg.lower_arm_max_rpm !== undefined) {
      resolved.lower_arm_max_rpm = msg.lower_arm_max_rpm;
    }
    else {
      resolved.lower_arm_max_rpm = 0.0
    }

    if (msg.upper_arm_max_rpm !== undefined) {
      resolved.upper_arm_max_rpm = msg.upper_arm_max_rpm;
    }
    else {
      resolved.upper_arm_max_rpm = 0.0
    }

    return resolved;
    }
};

module.exports = RPMLimits;
