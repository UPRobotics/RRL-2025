; Auto-generated. Do not edit!


(cl:in-package robotica_msgs-msg)


;//! \htmlinclude RPMLimits.msg.html

(cl:defclass <RPMLimits> (roslisp-msg-protocol:ros-message)
  ((mobility_max_rpm
    :reader mobility_max_rpm
    :initarg :mobility_max_rpm
    :type cl:float
    :initform 0.0)
   (flipper_max_rpm
    :reader flipper_max_rpm
    :initarg :flipper_max_rpm
    :type cl:float
    :initform 0.0)
   (lower_arm_max_rpm
    :reader lower_arm_max_rpm
    :initarg :lower_arm_max_rpm
    :type cl:float
    :initform 0.0)
   (upper_arm_max_rpm
    :reader upper_arm_max_rpm
    :initarg :upper_arm_max_rpm
    :type cl:float
    :initform 0.0))
)

(cl:defclass RPMLimits (<RPMLimits>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <RPMLimits>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'RPMLimits)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name robotica_msgs-msg:<RPMLimits> is deprecated: use robotica_msgs-msg:RPMLimits instead.")))

(cl:ensure-generic-function 'mobility_max_rpm-val :lambda-list '(m))
(cl:defmethod mobility_max_rpm-val ((m <RPMLimits>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:mobility_max_rpm-val is deprecated.  Use robotica_msgs-msg:mobility_max_rpm instead.")
  (mobility_max_rpm m))

(cl:ensure-generic-function 'flipper_max_rpm-val :lambda-list '(m))
(cl:defmethod flipper_max_rpm-val ((m <RPMLimits>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:flipper_max_rpm-val is deprecated.  Use robotica_msgs-msg:flipper_max_rpm instead.")
  (flipper_max_rpm m))

(cl:ensure-generic-function 'lower_arm_max_rpm-val :lambda-list '(m))
(cl:defmethod lower_arm_max_rpm-val ((m <RPMLimits>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:lower_arm_max_rpm-val is deprecated.  Use robotica_msgs-msg:lower_arm_max_rpm instead.")
  (lower_arm_max_rpm m))

(cl:ensure-generic-function 'upper_arm_max_rpm-val :lambda-list '(m))
(cl:defmethod upper_arm_max_rpm-val ((m <RPMLimits>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:upper_arm_max_rpm-val is deprecated.  Use robotica_msgs-msg:upper_arm_max_rpm instead.")
  (upper_arm_max_rpm m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <RPMLimits>) ostream)
  "Serializes a message object of type '<RPMLimits>"
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'mobility_max_rpm))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'flipper_max_rpm))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'lower_arm_max_rpm))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'upper_arm_max_rpm))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <RPMLimits>) istream)
  "Deserializes a message object of type '<RPMLimits>"
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'mobility_max_rpm) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'flipper_max_rpm) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'lower_arm_max_rpm) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'upper_arm_max_rpm) (roslisp-utils:decode-single-float-bits bits)))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<RPMLimits>)))
  "Returns string type for a message object of type '<RPMLimits>"
  "robotica_msgs/RPMLimits")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'RPMLimits)))
  "Returns string type for a message object of type 'RPMLimits"
  "robotica_msgs/RPMLimits")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<RPMLimits>)))
  "Returns md5sum for a message object of type '<RPMLimits>"
  "19b0fd6ff70537dd14f005570225bef3")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'RPMLimits)))
  "Returns md5sum for a message object of type 'RPMLimits"
  "19b0fd6ff70537dd14f005570225bef3")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<RPMLimits>)))
  "Returns full string definition for message of type '<RPMLimits>"
  (cl:format cl:nil "# RPM limits for different motor groups~%float32 mobility_max_rpm~%float32 flipper_max_rpm~%float32 lower_arm_max_rpm~%float32 upper_arm_max_rpm~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'RPMLimits)))
  "Returns full string definition for message of type 'RPMLimits"
  (cl:format cl:nil "# RPM limits for different motor groups~%float32 mobility_max_rpm~%float32 flipper_max_rpm~%float32 lower_arm_max_rpm~%float32 upper_arm_max_rpm~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <RPMLimits>))
  (cl:+ 0
     4
     4
     4
     4
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <RPMLimits>))
  "Converts a ROS message object to a list"
  (cl:list 'RPMLimits
    (cl:cons ':mobility_max_rpm (mobility_max_rpm msg))
    (cl:cons ':flipper_max_rpm (flipper_max_rpm msg))
    (cl:cons ':lower_arm_max_rpm (lower_arm_max_rpm msg))
    (cl:cons ':upper_arm_max_rpm (upper_arm_max_rpm msg))
))
