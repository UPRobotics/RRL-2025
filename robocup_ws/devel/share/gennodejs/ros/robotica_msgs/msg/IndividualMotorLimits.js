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

class IndividualMotorLimits {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.rpm_limits = null;
      this.duty_cycle_limits = null;
      this.stamp = null;
    }
    else {
      if (initObj.hasOwnProperty('rpm_limits')) {
        this.rpm_limits = initObj.rpm_limits
      }
      else {
        this.rpm_limits = [];
      }
      if (initObj.hasOwnProperty('duty_cycle_limits')) {
        this.duty_cycle_limits = initObj.duty_cycle_limits
      }
      else {
        this.duty_cycle_limits = [];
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
    // Serializes a message object of type IndividualMotorLimits
    // Serialize message field [rpm_limits]
    bufferOffset = _arraySerializer.float32(obj.rpm_limits, buffer, bufferOffset, null);
    // Serialize message field [duty_cycle_limits]
    bufferOffset = _arraySerializer.float32(obj.duty_cycle_limits, buffer, bufferOffset, null);
    // Serialize message field [stamp]
    bufferOffset = _serializer.time(obj.stamp, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type IndividualMotorLimits
    let len;
    let data = new IndividualMotorLimits(null);
    // Deserialize message field [rpm_limits]
    data.rpm_limits = _arrayDeserializer.float32(buffer, bufferOffset, null)
    // Deserialize message field [duty_cycle_limits]
    data.duty_cycle_limits = _arrayDeserializer.float32(buffer, bufferOffset, null)
    // Deserialize message field [stamp]
    data.stamp = _deserializer.time(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += 4 * object.rpm_limits.length;
    length += 4 * object.duty_cycle_limits.length;
    return length + 16;
  }

  static datatype() {
    // Returns string type for a message object
    return 'robotica_msgs/IndividualMotorLimits';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'eaddebd6422045dc62a164d3ac544b4e';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # Individual Motor Limits Message
    # Contains RPM and duty cycle limits for each motor individually
    
    # Arrays of limits for each motor (indexed by motor number - 1)
    # For example, index 0 = Motor 1, index 1 = Motor 2, etc.
    
    # RPM limits for each motor
    float32[] rpm_limits
    
    # Duty cycle limits for each motor (range 0.0 to 1.0)
    float32[] duty_cycle_limits
    
    # Timestamp
    time stamp
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new IndividualMotorLimits(null);
    if (msg.rpm_limits !== undefined) {
      resolved.rpm_limits = msg.rpm_limits;
    }
    else {
      resolved.rpm_limits = []
    }

    if (msg.duty_cycle_limits !== undefined) {
      resolved.duty_cycle_limits = msg.duty_cycle_limits;
    }
    else {
      resolved.duty_cycle_limits = []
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

module.exports = IndividualMotorLimits;
