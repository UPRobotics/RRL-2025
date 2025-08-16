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

class MotorConnectionStatus {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.motor_names = null;
      this.connection_status = null;
      this.last_seen = null;
      this.stamp = null;
    }
    else {
      if (initObj.hasOwnProperty('motor_names')) {
        this.motor_names = initObj.motor_names
      }
      else {
        this.motor_names = [];
      }
      if (initObj.hasOwnProperty('connection_status')) {
        this.connection_status = initObj.connection_status
      }
      else {
        this.connection_status = [];
      }
      if (initObj.hasOwnProperty('last_seen')) {
        this.last_seen = initObj.last_seen
      }
      else {
        this.last_seen = [];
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
    // Serializes a message object of type MotorConnectionStatus
    // Serialize message field [motor_names]
    bufferOffset = _arraySerializer.string(obj.motor_names, buffer, bufferOffset, null);
    // Serialize message field [connection_status]
    bufferOffset = _arraySerializer.bool(obj.connection_status, buffer, bufferOffset, null);
    // Serialize message field [last_seen]
    bufferOffset = _arraySerializer.string(obj.last_seen, buffer, bufferOffset, null);
    // Serialize message field [stamp]
    bufferOffset = _serializer.time(obj.stamp, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type MotorConnectionStatus
    let len;
    let data = new MotorConnectionStatus(null);
    // Deserialize message field [motor_names]
    data.motor_names = _arrayDeserializer.string(buffer, bufferOffset, null)
    // Deserialize message field [connection_status]
    data.connection_status = _arrayDeserializer.bool(buffer, bufferOffset, null)
    // Deserialize message field [last_seen]
    data.last_seen = _arrayDeserializer.string(buffer, bufferOffset, null)
    // Deserialize message field [stamp]
    data.stamp = _deserializer.time(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    object.motor_names.forEach((val) => {
      length += 4 + _getByteLength(val);
    });
    length += object.connection_status.length;
    object.last_seen.forEach((val) => {
      length += 4 + _getByteLength(val);
    });
    return length + 20;
  }

  static datatype() {
    // Returns string type for a message object
    return 'robotica_msgs/MotorConnectionStatus';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '74e668a1b6b8fe5fb345fb4b54315e6f';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # Motor Connection Status Message
    # Contains the connection status for each motor
    
    string[] motor_names           # Names of the motors
    bool[] connection_status       # True if connected, False if disconnected
    string[] last_seen            # Timestamp of last successful communication
    time stamp                    # Message timestamp
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new MotorConnectionStatus(null);
    if (msg.motor_names !== undefined) {
      resolved.motor_names = msg.motor_names;
    }
    else {
      resolved.motor_names = []
    }

    if (msg.connection_status !== undefined) {
      resolved.connection_status = msg.connection_status;
    }
    else {
      resolved.connection_status = []
    }

    if (msg.last_seen !== undefined) {
      resolved.last_seen = msg.last_seen;
    }
    else {
      resolved.last_seen = []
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

module.exports = MotorConnectionStatus;
