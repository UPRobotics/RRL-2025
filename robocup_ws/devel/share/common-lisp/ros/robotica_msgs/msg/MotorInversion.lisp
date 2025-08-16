; Auto-generated. Do not edit!


(cl:in-package robotica_msgs-msg)


;//! \htmlinclude MotorInversion.msg.html

(cl:defclass <MotorInversion> (roslisp-msg-protocol:ros-message)
  ((motor_inversions
    :reader motor_inversions
    :initarg :motor_inversions
    :type (cl:vector cl:boolean)
   :initform (cl:make-array 0 :element-type 'cl:boolean :initial-element cl:nil)))
)

(cl:defclass MotorInversion (<MotorInversion>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <MotorInversion>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'MotorInversion)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name robotica_msgs-msg:<MotorInversion> is deprecated: use robotica_msgs-msg:MotorInversion instead.")))

(cl:ensure-generic-function 'motor_inversions-val :lambda-list '(m))
(cl:defmethod motor_inversions-val ((m <MotorInversion>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:motor_inversions-val is deprecated.  Use robotica_msgs-msg:motor_inversions instead.")
  (motor_inversions m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <MotorInversion>) ostream)
  "Serializes a message object of type '<MotorInversion>"
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'motor_inversions))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if ele 1 0)) ostream))
   (cl:slot-value msg 'motor_inversions))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <MotorInversion>) istream)
  "Deserializes a message object of type '<MotorInversion>"
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'motor_inversions) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'motor_inversions)))
    (cl:dotimes (i __ros_arr_len)
    (cl:setf (cl:aref vals i) (cl:not (cl:zerop (cl:read-byte istream)))))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<MotorInversion>)))
  "Returns string type for a message object of type '<MotorInversion>"
  "robotica_msgs/MotorInversion")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'MotorInversion)))
  "Returns string type for a message object of type 'MotorInversion"
  "robotica_msgs/MotorInversion")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<MotorInversion>)))
  "Returns md5sum for a message object of type '<MotorInversion>"
  "b80d5eddf3a4209d8cfe941a01977c06")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'MotorInversion)))
  "Returns md5sum for a message object of type 'MotorInversion"
  "b80d5eddf3a4209d8cfe941a01977c06")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<MotorInversion>)))
  "Returns full string definition for message of type '<MotorInversion>"
  (cl:format cl:nil "# Motor Inversion Settings Message~%# Array of boolean values indicating whether each motor should be inverted~%# The array index corresponds to the motor index in the telemetry data~%# True = inverted, False = normal direction~%~%bool[] motor_inversions~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'MotorInversion)))
  "Returns full string definition for message of type 'MotorInversion"
  (cl:format cl:nil "# Motor Inversion Settings Message~%# Array of boolean values indicating whether each motor should be inverted~%# The array index corresponds to the motor index in the telemetry data~%# True = inverted, False = normal direction~%~%bool[] motor_inversions~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <MotorInversion>))
  (cl:+ 0
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'motor_inversions) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 1)))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <MotorInversion>))
  "Converts a ROS message object to a list"
  (cl:list 'MotorInversion
    (cl:cons ':motor_inversions (motor_inversions msg))
))
