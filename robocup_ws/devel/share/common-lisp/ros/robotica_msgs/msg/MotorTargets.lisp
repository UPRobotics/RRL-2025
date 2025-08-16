; Auto-generated. Do not edit!


(cl:in-package robotica_msgs-msg)


;//! \htmlinclude MotorTargets.msg.html

(cl:defclass <MotorTargets> (roslisp-msg-protocol:ros-message)
  ((target_rpm
    :reader target_rpm
    :initarg :target_rpm
    :type (cl:vector cl:float)
   :initform (cl:make-array 0 :element-type 'cl:float :initial-element 0.0))
   (target_duty_cycle
    :reader target_duty_cycle
    :initarg :target_duty_cycle
    :type (cl:vector cl:float)
   :initform (cl:make-array 0 :element-type 'cl:float :initial-element 0.0))
   (controller_inputs
    :reader controller_inputs
    :initarg :controller_inputs
    :type (cl:vector cl:string)
   :initform (cl:make-array 0 :element-type 'cl:string :initial-element ""))
   (header
    :reader header
    :initarg :header
    :type std_msgs-msg:Header
    :initform (cl:make-instance 'std_msgs-msg:Header)))
)

(cl:defclass MotorTargets (<MotorTargets>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <MotorTargets>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'MotorTargets)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name robotica_msgs-msg:<MotorTargets> is deprecated: use robotica_msgs-msg:MotorTargets instead.")))

(cl:ensure-generic-function 'target_rpm-val :lambda-list '(m))
(cl:defmethod target_rpm-val ((m <MotorTargets>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:target_rpm-val is deprecated.  Use robotica_msgs-msg:target_rpm instead.")
  (target_rpm m))

(cl:ensure-generic-function 'target_duty_cycle-val :lambda-list '(m))
(cl:defmethod target_duty_cycle-val ((m <MotorTargets>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:target_duty_cycle-val is deprecated.  Use robotica_msgs-msg:target_duty_cycle instead.")
  (target_duty_cycle m))

(cl:ensure-generic-function 'controller_inputs-val :lambda-list '(m))
(cl:defmethod controller_inputs-val ((m <MotorTargets>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:controller_inputs-val is deprecated.  Use robotica_msgs-msg:controller_inputs instead.")
  (controller_inputs m))

(cl:ensure-generic-function 'header-val :lambda-list '(m))
(cl:defmethod header-val ((m <MotorTargets>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:header-val is deprecated.  Use robotica_msgs-msg:header instead.")
  (header m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <MotorTargets>) ostream)
  "Serializes a message object of type '<MotorTargets>"
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'target_rpm))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (cl:let ((bits (roslisp-utils:encode-single-float-bits ele)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream)))
   (cl:slot-value msg 'target_rpm))
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'target_duty_cycle))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (cl:let ((bits (roslisp-utils:encode-single-float-bits ele)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream)))
   (cl:slot-value msg 'target_duty_cycle))
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'controller_inputs))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (cl:let ((__ros_str_len (cl:length ele)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_str_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_str_len) ostream))
  (cl:map cl:nil #'(cl:lambda (c) (cl:write-byte (cl:char-code c) ostream)) ele))
   (cl:slot-value msg 'controller_inputs))
  (roslisp-msg-protocol:serialize (cl:slot-value msg 'header) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <MotorTargets>) istream)
  "Deserializes a message object of type '<MotorTargets>"
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'target_rpm) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'target_rpm)))
    (cl:dotimes (i __ros_arr_len)
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:aref vals i) (roslisp-utils:decode-single-float-bits bits))))))
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'target_duty_cycle) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'target_duty_cycle)))
    (cl:dotimes (i __ros_arr_len)
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:aref vals i) (roslisp-utils:decode-single-float-bits bits))))))
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'controller_inputs) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'controller_inputs)))
    (cl:dotimes (i __ros_arr_len)
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:aref vals i) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:aref vals i) __ros_str_idx) (cl:code-char (cl:read-byte istream))))))))
  (roslisp-msg-protocol:deserialize (cl:slot-value msg 'header) istream)
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<MotorTargets>)))
  "Returns string type for a message object of type '<MotorTargets>"
  "robotica_msgs/MotorTargets")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'MotorTargets)))
  "Returns string type for a message object of type 'MotorTargets"
  "robotica_msgs/MotorTargets")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<MotorTargets>)))
  "Returns md5sum for a message object of type '<MotorTargets>"
  "9259e93fea4e8401d367274b238090ed")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'MotorTargets)))
  "Returns md5sum for a message object of type 'MotorTargets"
  "9259e93fea4e8401d367274b238090ed")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<MotorTargets>)))
  "Returns full string definition for message of type '<MotorTargets>"
  (cl:format cl:nil "# Motor target values for all motors~%# This message contains the target RPM and duty cycle values for each motor~%# as calculated from controller input and applied limits~%~%# Target RPM values for each motor (10 motors)~%float32[] target_rpm~%~%# Target duty cycle values for each motor (10 motors, range -1.0 to 1.0)~%float32[] target_duty_cycle~%~%# Controller input descriptions that generated these targets (for reference)~%string[] controller_inputs~%~%# Timestamp~%std_msgs/Header header~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'MotorTargets)))
  "Returns full string definition for message of type 'MotorTargets"
  (cl:format cl:nil "# Motor target values for all motors~%# This message contains the target RPM and duty cycle values for each motor~%# as calculated from controller input and applied limits~%~%# Target RPM values for each motor (10 motors)~%float32[] target_rpm~%~%# Target duty cycle values for each motor (10 motors, range -1.0 to 1.0)~%float32[] target_duty_cycle~%~%# Controller input descriptions that generated these targets (for reference)~%string[] controller_inputs~%~%# Timestamp~%std_msgs/Header header~%~%================================================================================~%MSG: std_msgs/Header~%# Standard metadata for higher-level stamped data types.~%# This is generally used to communicate timestamped data ~%# in a particular coordinate frame.~%# ~%# sequence ID: consecutively increasing ID ~%uint32 seq~%#Two-integer timestamp that is expressed as:~%# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')~%# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')~%# time-handling sugar is provided by the client library~%time stamp~%#Frame this data is associated with~%string frame_id~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <MotorTargets>))
  (cl:+ 0
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'target_rpm) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 4)))
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'target_duty_cycle) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 4)))
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'controller_inputs) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 4 (cl:length ele))))
     (roslisp-msg-protocol:serialization-length (cl:slot-value msg 'header))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <MotorTargets>))
  "Converts a ROS message object to a list"
  (cl:list 'MotorTargets
    (cl:cons ':target_rpm (target_rpm msg))
    (cl:cons ':target_duty_cycle (target_duty_cycle msg))
    (cl:cons ':controller_inputs (controller_inputs msg))
    (cl:cons ':header (header msg))
))
