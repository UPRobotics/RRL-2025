// Auto-generated. Do not edit!

// (in-package robotica_msgs.msg)


"use strict";

const _serializer = _ros_msg_utils.Serialize;
const _arraySerializer = _serializer.Array;
const _deserializer = _ros_msg_utils.Deserialize;
const _arrayDeserializer = _deserializer.Array;
const _finder = _ros_msg_utils.Find;
const _getByteLength = _ros_msg_utils.getByteLength;
let std_msgs = _finder('std_msgs');

//-----------------------------------------------------------

class MotorTargets {
  constructor(initObj={}) {
    if (initObj === null) {
      // initObj === null is a special case for deserialization where we don't initialize fields
      this.target_rpm = null;
      this.target_duty_cycle = null;
      this.controller_inputs = null;
      this.header = null;
    }
    else {
      if (initObj.hasOwnProperty('target_rpm')) {
        this.target_rpm = initObj.target_rpm
      }
      else {
        this.target_rpm = [];
      }
      if (initObj.hasOwnProperty('target_duty_cycle')) {
        this.target_duty_cycle = initObj.target_duty_cycle
      }
      else {
        this.target_duty_cycle = [];
      }
      if (initObj.hasOwnProperty('controller_inputs')) {
        this.controller_inputs = initObj.controller_inputs
      }
      else {
        this.controller_inputs = [];
      }
      if (initObj.hasOwnProperty('header')) {
        this.header = initObj.header
      }
      else {
        this.header = new std_msgs.msg.Header();
      }
    }
  }

  static serialize(obj, buffer, bufferOffset) {
    // Serializes a message object of type MotorTargets
    // Serialize message field [target_rpm]
    bufferOffset = _arraySerializer.float32(obj.target_rpm, buffer, bufferOffset, null);
    // Serialize message field [target_duty_cycle]
    bufferOffset = _arraySerializer.float32(obj.target_duty_cycle, buffer, bufferOffset, null);
    // Serialize message field [controller_inputs]
    bufferOffset = _arraySerializer.string(obj.controller_inputs, buffer, bufferOffset, null);
    // Serialize message field [header]
    bufferOffset = std_msgs.msg.Header.serialize(obj.header, buffer, bufferOffset);
    return bufferOffset;
  }

  static deserialize(buffer, bufferOffset=[0]) {
    //deserializes a message object of type MotorTargets
    let len;
    let data = new MotorTargets(null);
    // Deserialize message field [target_rpm]
    data.target_rpm = _arrayDeserializer.float32(buffer, bufferOffset, null)
    // Deserialize message field [target_duty_cycle]
    data.target_duty_cycle = _arrayDeserializer.float32(buffer, bufferOffset, null)
    // Deserialize message field [controller_inputs]
    data.controller_inputs = _arrayDeserializer.string(buffer, bufferOffset, null)
    // Deserialize message field [header]
    data.header = std_msgs.msg.Header.deserialize(buffer, bufferOffset);
    return data;
  }

  static getMessageSize(object) {
    let length = 0;
    length += 4 * object.target_rpm.length;
    length += 4 * object.target_duty_cycle.length;
    object.controller_inputs.forEach((val) => {
      length += 4 + _getByteLength(val);
    });
    length += std_msgs.msg.Header.getMessageSize(object.header);
    return length + 12;
  }

  static datatype() {
    // Returns string type for a message object
    return 'robotica_msgs/MotorTargets';
  }

  static md5sum() {
    //Returns md5sum for a message object
    return '9259e93fea4e8401d367274b238090ed';
  }

  static messageDefinition() {
    // Returns full string definition for message
    return `
    # Motor target values for all motors
    # This message contains the target RPM and duty cycle values for each motor
    # as calculated from controller input and applied limits
    
    # Target RPM values for each motor (10 motors)
    float32[] target_rpm
    
    # Target duty cycle values for each motor (10 motors, range -1.0 to 1.0)
    float32[] target_duty_cycle
    
    # Controller input descriptions that generated these targets (for reference)
    string[] controller_inputs
    
    # Timestamp
    std_msgs/Header header
    
    ================================================================================
    MSG: std_msgs/Header
    # Standard metadata for higher-level stamped data types.
    # This is generally used to communicate timestamped data 
    # in a particular coordinate frame.
    # 
    # sequence ID: consecutively increasing ID 
    uint32 seq
    #Two-integer timestamp that is expressed as:
    # * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
    # * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
    # time-handling sugar is provided by the client library
    time stamp
    #Frame this data is associated with
    string frame_id
    
    `;
  }

  static Resolve(msg) {
    // deep-construct a valid message object instance of whatever was passed in
    if (typeof msg !== 'object' || msg === null) {
      msg = {};
    }
    const resolved = new MotorTargets(null);
    if (msg.target_rpm !== undefined) {
      resolved.target_rpm = msg.target_rpm;
    }
    else {
      resolved.target_rpm = []
    }

    if (msg.target_duty_cycle !== undefined) {
      resolved.target_duty_cycle = msg.target_duty_cycle;
    }
    else {
      resolved.target_duty_cycle = []
    }

    if (msg.controller_inputs !== undefined) {
      resolved.controller_inputs = msg.controller_inputs;
    }
    else {
      resolved.controller_inputs = []
    }

    if (msg.header !== undefined) {
      resolved.header = std_msgs.msg.Header.Resolve(msg.header)
    }
    else {
      resolved.header = new std_msgs.msg.Header()
    }

    return resolved;
    }
};

module.exports = MotorTargets;
