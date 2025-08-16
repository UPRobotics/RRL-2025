; Auto-generated. Do not edit!


(cl:in-package robotica_msgs-msg)


;//! \htmlinclude RPMTarget.msg.html

(cl:defclass <RPMTarget> (roslisp-msg-protocol:ros-message)
  ((mobility_target_rpm
    :reader mobility_target_rpm
    :initarg :mobility_target_rpm
    :type cl:float
    :initform 0.0)
   (flipper_target_rpm
    :reader flipper_target_rpm
    :initarg :flipper_target_rpm
    :type cl:float
    :initform 0.0)
   (lower_arm_target_rpm
    :reader lower_arm_target_rpm
    :initarg :lower_arm_target_rpm
    :type cl:float
    :initform 0.0)
   (upper_arm_target_rpm
    :reader upper_arm_target_rpm
    :initarg :upper_arm_target_rpm
    :type cl:float
    :initform 0.0)
   (mobility_axis_value
    :reader mobility_axis_value
    :initarg :mobility_axis_value
    :type cl:float
    :initform 0.0)
   (flipper_axis_value
    :reader flipper_axis_value
    :initarg :flipper_axis_value
    :type cl:float
    :initform 0.0)
   (lower_arm_axis_value
    :reader lower_arm_axis_value
    :initarg :lower_arm_axis_value
    :type cl:float
    :initform 0.0)
   (upper_arm_axis_value
    :reader upper_arm_axis_value
    :initarg :upper_arm_axis_value
    :type cl:float
    :initform 0.0))
)

(cl:defclass RPMTarget (<RPMTarget>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <RPMTarget>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'RPMTarget)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name robotica_msgs-msg:<RPMTarget> is deprecated: use robotica_msgs-msg:RPMTarget instead.")))

(cl:ensure-generic-function 'mobility_target_rpm-val :lambda-list '(m))
(cl:defmethod mobility_target_rpm-val ((m <RPMTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:mobility_target_rpm-val is deprecated.  Use robotica_msgs-msg:mobility_target_rpm instead.")
  (mobility_target_rpm m))

(cl:ensure-generic-function 'flipper_target_rpm-val :lambda-list '(m))
(cl:defmethod flipper_target_rpm-val ((m <RPMTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:flipper_target_rpm-val is deprecated.  Use robotica_msgs-msg:flipper_target_rpm instead.")
  (flipper_target_rpm m))

(cl:ensure-generic-function 'lower_arm_target_rpm-val :lambda-list '(m))
(cl:defmethod lower_arm_target_rpm-val ((m <RPMTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:lower_arm_target_rpm-val is deprecated.  Use robotica_msgs-msg:lower_arm_target_rpm instead.")
  (lower_arm_target_rpm m))

(cl:ensure-generic-function 'upper_arm_target_rpm-val :lambda-list '(m))
(cl:defmethod upper_arm_target_rpm-val ((m <RPMTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:upper_arm_target_rpm-val is deprecated.  Use robotica_msgs-msg:upper_arm_target_rpm instead.")
  (upper_arm_target_rpm m))

(cl:ensure-generic-function 'mobility_axis_value-val :lambda-list '(m))
(cl:defmethod mobility_axis_value-val ((m <RPMTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:mobility_axis_value-val is deprecated.  Use robotica_msgs-msg:mobility_axis_value instead.")
  (mobility_axis_value m))

(cl:ensure-generic-function 'flipper_axis_value-val :lambda-list '(m))
(cl:defmethod flipper_axis_value-val ((m <RPMTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:flipper_axis_value-val is deprecated.  Use robotica_msgs-msg:flipper_axis_value instead.")
  (flipper_axis_value m))

(cl:ensure-generic-function 'lower_arm_axis_value-val :lambda-list '(m))
(cl:defmethod lower_arm_axis_value-val ((m <RPMTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:lower_arm_axis_value-val is deprecated.  Use robotica_msgs-msg:lower_arm_axis_value instead.")
  (lower_arm_axis_value m))

(cl:ensure-generic-function 'upper_arm_axis_value-val :lambda-list '(m))
(cl:defmethod upper_arm_axis_value-val ((m <RPMTarget>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:upper_arm_axis_value-val is deprecated.  Use robotica_msgs-msg:upper_arm_axis_value instead.")
  (upper_arm_axis_value m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <RPMTarget>) ostream)
  "Serializes a message object of type '<RPMTarget>"
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'mobility_target_rpm))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'flipper_target_rpm))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'lower_arm_target_rpm))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'upper_arm_target_rpm))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'mobility_axis_value))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'flipper_axis_value))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'lower_arm_axis_value))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'upper_arm_axis_value))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <RPMTarget>) istream)
  "Deserializes a message object of type '<RPMTarget>"
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'mobility_target_rpm) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'flipper_target_rpm) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'lower_arm_target_rpm) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'upper_arm_target_rpm) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'mobility_axis_value) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'flipper_axis_value) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'lower_arm_axis_value) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'upper_arm_axis_value) (roslisp-utils:decode-single-float-bits bits)))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<RPMTarget>)))
  "Returns string type for a message object of type '<RPMTarget>"
  "robotica_msgs/RPMTarget")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'RPMTarget)))
  "Returns string type for a message object of type 'RPMTarget"
  "robotica_msgs/RPMTarget")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<RPMTarget>)))
  "Returns md5sum for a message object of type '<RPMTarget>"
  "c9be8add4a9bb1a481abfecee6e5f533")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'RPMTarget)))
  "Returns md5sum for a message object of type 'RPMTarget"
  "c9be8add4a9bb1a481abfecee6e5f533")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<RPMTarget>)))
  "Returns full string definition for message of type '<RPMTarget>"
  (cl:format cl:nil "# RPM targets for different motor groups~%float32 mobility_target_rpm~%float32 flipper_target_rpm~%float32 lower_arm_target_rpm~%float32 upper_arm_target_rpm~%~%# Controller input values (for reference)~%float32 mobility_axis_value~%float32 flipper_axis_value~%float32 lower_arm_axis_value~%float32 upper_arm_axis_value~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'RPMTarget)))
  "Returns full string definition for message of type 'RPMTarget"
  (cl:format cl:nil "# RPM targets for different motor groups~%float32 mobility_target_rpm~%float32 flipper_target_rpm~%float32 lower_arm_target_rpm~%float32 upper_arm_target_rpm~%~%# Controller input values (for reference)~%float32 mobility_axis_value~%float32 flipper_axis_value~%float32 lower_arm_axis_value~%float32 upper_arm_axis_value~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <RPMTarget>))
  (cl:+ 0
     4
     4
     4
     4
     4
     4
     4
     4
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <RPMTarget>))
  "Converts a ROS message object to a list"
  (cl:list 'RPMTarget
    (cl:cons ':mobility_target_rpm (mobility_target_rpm msg))
    (cl:cons ':flipper_target_rpm (flipper_target_rpm msg))
    (cl:cons ':lower_arm_target_rpm (lower_arm_target_rpm msg))
    (cl:cons ':upper_arm_target_rpm (upper_arm_target_rpm msg))
    (cl:cons ':mobility_axis_value (mobility_axis_value msg))
    (cl:cons ':flipper_axis_value (flipper_axis_value msg))
    (cl:cons ':lower_arm_axis_value (lower_arm_axis_value msg))
    (cl:cons ':upper_arm_axis_value (upper_arm_axis_value msg))
))
