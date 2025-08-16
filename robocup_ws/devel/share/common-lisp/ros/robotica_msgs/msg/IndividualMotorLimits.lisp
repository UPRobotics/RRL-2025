; Auto-generated. Do not edit!


(cl:in-package robotica_msgs-msg)


;//! \htmlinclude IndividualMotorLimits.msg.html

(cl:defclass <IndividualMotorLimits> (roslisp-msg-protocol:ros-message)
  ((rpm_limits
    :reader rpm_limits
    :initarg :rpm_limits
    :type (cl:vector cl:float)
   :initform (cl:make-array 0 :element-type 'cl:float :initial-element 0.0))
   (duty_cycle_limits
    :reader duty_cycle_limits
    :initarg :duty_cycle_limits
    :type (cl:vector cl:float)
   :initform (cl:make-array 0 :element-type 'cl:float :initial-element 0.0))
   (stamp
    :reader stamp
    :initarg :stamp
    :type cl:real
    :initform 0))
)

(cl:defclass IndividualMotorLimits (<IndividualMotorLimits>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <IndividualMotorLimits>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'IndividualMotorLimits)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name robotica_msgs-msg:<IndividualMotorLimits> is deprecated: use robotica_msgs-msg:IndividualMotorLimits instead.")))

(cl:ensure-generic-function 'rpm_limits-val :lambda-list '(m))
(cl:defmethod rpm_limits-val ((m <IndividualMotorLimits>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:rpm_limits-val is deprecated.  Use robotica_msgs-msg:rpm_limits instead.")
  (rpm_limits m))

(cl:ensure-generic-function 'duty_cycle_limits-val :lambda-list '(m))
(cl:defmethod duty_cycle_limits-val ((m <IndividualMotorLimits>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:duty_cycle_limits-val is deprecated.  Use robotica_msgs-msg:duty_cycle_limits instead.")
  (duty_cycle_limits m))

(cl:ensure-generic-function 'stamp-val :lambda-list '(m))
(cl:defmethod stamp-val ((m <IndividualMotorLimits>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:stamp-val is deprecated.  Use robotica_msgs-msg:stamp instead.")
  (stamp m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <IndividualMotorLimits>) ostream)
  "Serializes a message object of type '<IndividualMotorLimits>"
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'rpm_limits))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (cl:let ((bits (roslisp-utils:encode-single-float-bits ele)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream)))
   (cl:slot-value msg 'rpm_limits))
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'duty_cycle_limits))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (cl:let ((bits (roslisp-utils:encode-single-float-bits ele)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream)))
   (cl:slot-value msg 'duty_cycle_limits))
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
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <IndividualMotorLimits>) istream)
  "Deserializes a message object of type '<IndividualMotorLimits>"
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'rpm_limits) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'rpm_limits)))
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
  (cl:setf (cl:slot-value msg 'duty_cycle_limits) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'duty_cycle_limits)))
    (cl:dotimes (i __ros_arr_len)
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:aref vals i) (roslisp-utils:decode-single-float-bits bits))))))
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
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<IndividualMotorLimits>)))
  "Returns string type for a message object of type '<IndividualMotorLimits>"
  "robotica_msgs/IndividualMotorLimits")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'IndividualMotorLimits)))
  "Returns string type for a message object of type 'IndividualMotorLimits"
  "robotica_msgs/IndividualMotorLimits")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<IndividualMotorLimits>)))
  "Returns md5sum for a message object of type '<IndividualMotorLimits>"
  "eaddebd6422045dc62a164d3ac544b4e")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'IndividualMotorLimits)))
  "Returns md5sum for a message object of type 'IndividualMotorLimits"
  "eaddebd6422045dc62a164d3ac544b4e")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<IndividualMotorLimits>)))
  "Returns full string definition for message of type '<IndividualMotorLimits>"
  (cl:format cl:nil "# Individual Motor Limits Message~%# Contains RPM and duty cycle limits for each motor individually~%~%# Arrays of limits for each motor (indexed by motor number - 1)~%# For example, index 0 = Motor 1, index 1 = Motor 2, etc.~%~%# RPM limits for each motor~%float32[] rpm_limits~%~%# Duty cycle limits for each motor (range 0.0 to 1.0)~%float32[] duty_cycle_limits~%~%# Timestamp~%time stamp~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'IndividualMotorLimits)))
  "Returns full string definition for message of type 'IndividualMotorLimits"
  (cl:format cl:nil "# Individual Motor Limits Message~%# Contains RPM and duty cycle limits for each motor individually~%~%# Arrays of limits for each motor (indexed by motor number - 1)~%# For example, index 0 = Motor 1, index 1 = Motor 2, etc.~%~%# RPM limits for each motor~%float32[] rpm_limits~%~%# Duty cycle limits for each motor (range 0.0 to 1.0)~%float32[] duty_cycle_limits~%~%# Timestamp~%time stamp~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <IndividualMotorLimits>))
  (cl:+ 0
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'rpm_limits) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 4)))
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'duty_cycle_limits) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 4)))
     8
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <IndividualMotorLimits>))
  "Converts a ROS message object to a list"
  (cl:list 'IndividualMotorLimits
    (cl:cons ':rpm_limits (rpm_limits msg))
    (cl:cons ':duty_cycle_limits (duty_cycle_limits msg))
    (cl:cons ':stamp (stamp msg))
))
