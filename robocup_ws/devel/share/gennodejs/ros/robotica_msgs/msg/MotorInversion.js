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

class MotorInversion {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.motor_inversions = null;
    }
    else {
      if (initObj.hasOwnProperty('motor_inversions')) {
        this.motor_inversions = initObj.motor_inversions
      }
      else {
        this.motor_inversions = [];
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type MotorInversion
    // Serialize message field [motor_inversions]
    bufferOffset = _arraySerializer.bool(obj.motor_inversions, buffer, bufferOffset, null);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type MotorInversion
    let len;
    let data = new MotorInversion(null);
    // Deserialize message field [motor_inversions]
    data.motor_inversions = _arrayDeserializer.bool(buffer, bufferOffset, null)
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += object.motor_inversions.length;
    return length + 4;
  }

  static datatype() {
    // Returns string type for a message object
    return 'robotica_msgs/MotorInversion';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return 'b80d5eddf3a4209d8cfe941a01977c06';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # Motor Inversion Settings Message
    # Array of boolean values indicating whether each motor should be inverted
    # The array index corresponds to the motor index in the telemetry data
    # True = inverted, False = normal direction
    
    bool[] motor_inversions
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new MotorInversion(null);
    if (msg.motor_inversions !== undefined) {
      resolved.motor_inversions = msg.motor_inversions;
    }
    else {
      resolved.motor_inversions = []
    }

    return resolved;
    }
};

module.exports = MotorInversion;
