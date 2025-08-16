; Auto-generated. Do not edit!


(cl:in-package robotica_msgs-msg)


;//! \htmlinclude IndividualMotorTest.msg.html

(cl:defclass <IndividualMotorTest> (roslisp-msg-protocol:ros-message)
  ((motor_index
    :reader motor_index
    :initarg :motor_index
    :type cl:integer
    :initform 0)
   (control_mode
    :reader control_mode
    :initarg :control_mode
    :type cl:integer
    :initform 0)
   (target_value
    :reader target_value
    :initarg :target_value
    :type cl:float
    :initform 0.0)
   (enable
    :reader enable
    :initarg :enable
    :type cl:boolean
    :initform cl:nil))
)

(cl:defclass IndividualMotorTest (<IndividualMotorTest>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <IndividualMotorTest>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'IndividualMotorTest)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name robotica_msgs-msg:<IndividualMotorTest> is deprecated: use robotica_msgs-msg:IndividualMotorTest instead.")))

(cl:ensure-generic-function 'motor_index-val :lambda-list '(m))
(cl:defmethod motor_index-val ((m <IndividualMotorTest>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:motor_index-val is deprecated.  Use robotica_msgs-msg:motor_index instead.")
  (motor_index m))

(cl:ensure-generic-function 'control_mode-val :lambda-list '(m))
(cl:defmethod control_mode-val ((m <IndividualMotorTest>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:control_mode-val is deprecated.  Use robotica_msgs-msg:control_mode instead.")
  (control_mode m))

(cl:ensure-generic-function 'target_value-val :lambda-list '(m))
(cl:defmethod target_value-val ((m <IndividualMotorTest>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:target_value-val is deprecated.  Use robotica_msgs-msg:target_value instead.")
  (target_value m))

(cl:ensure-generic-function 'enable-val :lambda-list '(m))
(cl:defmethod enable-val ((m <IndividualMotorTest>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:enable-val is deprecated.  Use robotica_msgs-msg:enable instead.")
  (enable m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <IndividualMotorTest>) ostream)
  "Serializes a message object of type '<IndividualMotorTest>"
  (cl:let* ((signed (cl:slot-value msg 'motor_index)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
  (cl:let* ((signed (cl:slot-value msg 'control_mode)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'target_value))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if (cl:slot-value msg 'enable) 1 0)) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <IndividualMotorTest>) istream)
  "Deserializes a message object of type '<IndividualMotorTest>"
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'motor_index) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'control_mode) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'target_value) (roslisp-utils:decode-single-float-bits bits)))
    (cl:setf (cl:slot-value msg 'enable) (cl:not (cl:zerop (cl:read-byte istream))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<IndividualMotorTest>)))
  "Returns string type for a message object of type '<IndividualMotorTest>"
  "robotica_msgs/IndividualMotorTest")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'IndividualMotorTest)))
  "Returns string type for a message object of type 'IndividualMotorTest"
  "robotica_msgs/IndividualMotorTest")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<IndividualMotorTest>)))
  "Returns md5sum for a message object of type '<IndividualMotorTest>"
  "1525e60fe016389b6edcf6f97a4f9fa3")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'IndividualMotorTest)))
  "Returns md5sum for a message object of type 'IndividualMotorTest"
  "1525e60fe016389b6edcf6f97a4f9fa3")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<IndividualMotorTest>)))
  "Returns full string definition for message of type '<IndividualMotorTest>"
  (cl:format cl:nil "# Individual motor test command~%# Used to test individual motors with specific RPM or duty cycle values~%~%# Motor index (0-9 for 10 motors)~%int32 motor_index~%~%# Control mode: 0 = RPM, 1 = Duty Cycle~%int32 control_mode~%~%# Target value (RPM if control_mode=0, duty cycle -1.0 to 1.0 if control_mode=1)~%float32 target_value~%~%# Enable/disable the motor (true = start sending commands, false = stop)~%bool enable~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'IndividualMotorTest)))
  "Returns full string definition for message of type 'IndividualMotorTest"
  (cl:format cl:nil "# Individual motor test command~%# Used to test individual motors with specific RPM or duty cycle values~%~%# Motor index (0-9 for 10 motors)~%int32 motor_index~%~%# Control mode: 0 = RPM, 1 = Duty Cycle~%int32 control_mode~%~%# Target value (RPM if control_mode=0, duty cycle -1.0 to 1.0 if control_mode=1)~%float32 target_value~%~%# Enable/disable the motor (true = start sending commands, false = stop)~%bool enable~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <IndividualMotorTest>))
  (cl:+ 0
     4
     4
     4
     1
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <IndividualMotorTest>))
  "Converts a ROS message object to a list"
  (cl:list 'IndividualMotorTest
    (cl:cons ':motor_index (motor_index msg))
    (cl:cons ':control_mode (control_mode msg))
    (cl:cons ':target_value (target_value msg))
    (cl:cons ':enable (enable msg))
))
