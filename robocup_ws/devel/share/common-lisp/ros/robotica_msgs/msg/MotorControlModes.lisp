; Auto-generated. Do not edit!


(cl:in-package robotica_msgs-msg)


;//! \htmlinclude MotorControlModes.msg.html

(cl:defclass <MotorControlModes> (roslisp-msg-protocol:ros-message)
  ((motor_control_modes
    :reader motor_control_modes
    :initarg :motor_control_modes
    :type (cl:vector cl:fixnum)
   :initform (cl:make-array 0 :element-type 'cl:fixnum :initial-element 0))
   (stamp
    :reader stamp
    :initarg :stamp
    :type cl:real
    :initform 0))
)

(cl:defclass MotorControlModes (<MotorControlModes>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <MotorControlModes>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'MotorControlModes)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name robotica_msgs-msg:<MotorControlModes> is deprecated: use robotica_msgs-msg:MotorControlModes instead.")))

(cl:ensure-generic-function 'motor_control_modes-val :lambda-list '(m))
(cl:defmethod motor_control_modes-val ((m <MotorControlModes>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:motor_control_modes-val is deprecated.  Use robotica_msgs-msg:motor_control_modes instead.")
  (motor_control_modes m))

(cl:ensure-generic-function 'stamp-val :lambda-list '(m))
(cl:defmethod stamp-val ((m <MotorControlModes>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:stamp-val is deprecated.  Use robotica_msgs-msg:stamp instead.")
  (stamp m))
(cl:defmethod roslisp-msg-protocol:symbol-codes ((msg-type (cl:eql '<MotorControlModes>)))
    "Constants for message type '<MotorControlModes>"
  '((:RPM_MODE . 0)
    (:DUTY_CYCLE_MODE . 1))
)
(cl:defmethod roslisp-msg-protocol:symbol-codes ((msg-type (cl:eql 'MotorControlModes)))
    "Constants for message type 'MotorControlModes"
  '((:RPM_MODE . 0)
    (:DUTY_CYCLE_MODE . 1))
)
(cl:defmethod roslisp-msg-protocol:serialize ((msg <MotorControlModes>) ostream)
  "Serializes a message object of type '<MotorControlModes>"
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'motor_control_modes))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (cl:write-byte (cl:ldb (cl:byte 8 0) ele) ostream))
   (cl:slot-value msg 'motor_control_modes))
  (cl:let ((__sec (cl:floor (cl:slot-value msg 'stamp)))
        (__nsec (cl:round (cl:* 1e9 (cl:- (cl:slot-value msg 'stamp) (cl:floor (cl:slot-value msg 'stamp)))))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __sec) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __sec) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __sec) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __sec) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 0) __nsec) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __nsec) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __nsec) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __nsec) ostream))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <MotorControlModes>) istream)
  "Deserializes a message object of type '<MotorControlModes>"
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'motor_control_modes) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'motor_control_modes)))
    (cl:dotimes (i __ros_arr_len)
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:aref vals i)) (cl:read-byte istream)))))
    (cl:let ((__sec 0) (__nsec 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __sec) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __sec) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __sec) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __sec) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 0) __nsec) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __nsec) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __nsec) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __nsec) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'stamp) (cl:+ (cl:coerce __sec 'cl:double-float) (cl:/ __nsec 1e9))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<MotorControlModes>)))
  "Returns string type for a message object of type '<MotorControlModes>"
  "robotica_msgs/MotorControlModes")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'MotorControlModes)))
  "Returns string type for a message object of type 'MotorControlModes"
  "robotica_msgs/MotorControlModes")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<MotorControlModes>)))
  "Returns md5sum for a message object of type '<MotorControlModes>"
  "ac0db9b2e791457b4d2e05d0ab20b89c")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'MotorControlModes)))
  "Returns md5sum for a message object of type 'MotorControlModes"
  "ac0db9b2e791457b4d2e05d0ab20b89c")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<MotorControlModes>)))
  "Returns full string definition for message of type '<MotorControlModes>"
  (cl:format cl:nil "# Motor Control Modes Message~%# Contains the control mode (RPM or duty cycle) for each motor~%~%# Control mode constants~%uint8 RPM_MODE = 0~%uint8 DUTY_CYCLE_MODE = 1~%~%# Array of control modes for each motor (0 = RPM, 1 = duty cycle)~%uint8[] motor_control_modes~%~%# Timestamp~%time stamp~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'MotorControlModes)))
  "Returns full string definition for message of type 'MotorControlModes"
  (cl:format cl:nil "# Motor Control Modes Message~%# Contains the control mode (RPM or duty cycle) for each motor~%~%# Control mode constants~%uint8 RPM_MODE = 0~%uint8 DUTY_CYCLE_MODE = 1~%~%# Array of control modes for each motor (0 = RPM, 1 = duty cycle)~%uint8[] motor_control_modes~%~%# Timestamp~%time stamp~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <MotorControlModes>))
  (cl:+ 0
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'motor_control_modes) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 1)))
     8
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <MotorControlModes>))
  "Converts a ROS message object to a list"
  (cl:list 'MotorControlModes
    (cl:cons ':motor_control_modes (motor_control_modes msg))
    (cl:cons ':stamp (stamp msg))
))
