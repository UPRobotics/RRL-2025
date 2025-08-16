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

class MotorNames {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.motor_names = null;
      this.serial_ports = null;
      this.stamp = null;
    }
    else {
      if (initObj.hasOwnProperty('motor_names')) {
        this.motor_names = initObj.motor_names
      }
      else {
        this.motor_names = [];
      }
      if (initObj.hasOwnProperty('serial_ports')) {
        this.serial_ports = initObj.serial_ports
      }
      else {
        this.serial_ports = [];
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
    // Serializes a message object of type MotorNames
    // Serialize message field [motor_names]
    bufferOffset = _arraySerializer.string(obj.motor_names, buffer, bufferOffset, null);
    // Serialize message field [serial_ports]
    bufferOffset = _arraySerializer.string(obj.serial_ports, buffer, bufferOffset, null);
    // Serialize message field [stamp]
    bufferOffset = _serializer.time(obj.stamp, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type MotorNames
    let len;
    let data = new MotorNames(null);
    // Deserialize message field [motor_names]
    data.motor_names = _arrayDeserializer.string(buffer, bufferOffset, null)
    // Deserialize message field [serial_ports]
    data.serial_ports = _arrayDeserializer.string(buffer, bufferOffset, null)
    // Deserialize message field [stamp]
    data.stamp = _deserializer.time(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    object.motor_names.forEach((val) => {
      length += 4 + _getByteLength(val);
    });
    object.serial_ports.forEach((val) => {
      length += 4 + _getByteLength(val);
    });
    return length + 16;
  }

  static datatype() {
    // Returns string type for a message object
    return 'robotica_msgs/MotorNames';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '4d2800ae35e1831ff78974745f5e168d';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # Motor Names Message
    # Contains the names/descriptions of all motors in the robot system
    
    # Array of motor names corresponding to Motor 1, Motor 2, etc.
    string[] motor_names
    
    # Array of serial ports corresponding to Motor 1, Motor 2, etc.
    string[] serial_ports
    
    # Timestamp
    time stamp
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new MotorNames(null);
    if (msg.motor_names !== undefined) {
      resolved.motor_names = msg.motor_names;
    }
    else {
      resolved.motor_names = []
    }

    if (msg.serial_ports !== undefined) {
      resolved.serial_ports = msg.serial_ports;
    }
    else {
      resolved.serial_ports = []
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

module.exports = MotorNames;
