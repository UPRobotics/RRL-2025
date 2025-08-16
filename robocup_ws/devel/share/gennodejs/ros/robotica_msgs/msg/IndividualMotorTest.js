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

class IndividualMotorTest {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.motor_index = null;
      this.control_mode = null;
      this.target_value = null;
      this.enable = null;
    }
    else {
      if (initObj.hasOwnProperty('motor_index')) {
        this.motor_index = initObj.motor_index
      }
      else {
        this.motor_index = 0;
      }
      if (initObj.hasOwnProperty('control_mode')) {
        this.control_mode = initObj.control_mode
      }
      else {
        this.control_mode = 0;
      }
      if (initObj.hasOwnProperty('target_value')) {
        this.target_value = initObj.target_value
      }
      else {
        this.target_value = 0.0;
      }
      if (initObj.hasOwnProperty('enable')) {
        this.enable = initObj.enable
      }
      else {
        this.enable = false;
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type IndividualMotorTest
    // Serialize message field [motor_index]
    bufferOffset = _serializer.int32(obj.motor_index, buffer, bufferOffset);
    // Serialize message field [control_mode]
    bufferOffset = _serializer.int32(obj.control_mode, buffer, bufferOffset);
    // Serialize message field [target_value]
    bufferOffset = _serializer.float32(obj.target_value, buffer, bufferOffset);
    // Serialize message field [enable]
    bufferOffset = _serializer.bool(obj.enable, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type IndividualMotorTest
    let len;
    let data = new IndividualMotorTest(null);
    // Deserialize message field [motor_index]
    data.motor_index = _deserializer.int32(buffer, bufferOffset);
    // Deserialize message field [control_mode]
    data.control_mode = _deserializer.int32(buffer, bufferOffset);
    // Deserialize message field [target_value]
    data.target_value = _deserializer.float32(buffer, bufferOffset);
    // Deserialize message field [enable]
    data.enable = _deserializer.bool(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    return 13;
  }

  static datatype() {
    // Returns string type for a message object
    return 'robotica_msgs/IndividualMotorTest';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '1525e60fe016389b6edcf6f97a4f9fa3';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # Individual motor test command
    # Used to test individual motors with specific RPM or duty cycle values
    
    # Motor index (0-9 for 10 motors)
    int32 motor_index
    
    # Control mode: 0 = RPM, 1 = Duty Cycle
    int32 control_mode
    
    # Target value (RPM if control_mode=0, duty cycle -1.0 to 1.0 if control_mode=1)
    float32 target_value
    
    # Enable/disable the motor (true = start sending commands, false = stop)
    bool enable
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new IndividualMotorTest(null);
    if (msg.motor_index !== undefined) {
      resolved.motor_index = msg.motor_index;
    }
    else {
      resolved.motor_index = 0
    }

    if (msg.control_mode !== undefined) {
      resolved.control_mode = msg.control_mode;
    }
    else {
      resolved.control_mode = 0
    }

    if (msg.target_value !== undefined) {
      resolved.target_value = msg.target_value;
    }
    else {
      resolved.target_value = 0.0
    }

    if (msg.enable !== undefined) {
      resolved.enable = msg.enable;
    }
    else {
      resolved.enable = false
    }

    return resolved;
    }
};

module.exports = IndividualMotorTest;
