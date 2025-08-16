; Auto-generated. Do not edit!


(cl:in-package robotica_msgs-msg)


;//! \htmlinclude MotorNames.msg.html

(cl:defclass <MotorNames> (roslisp-msg-protocol:ros-message)
  ((motor_names
    :reader motor_names
    :initarg :motor_names
    :type (cl:vector cl:string)
   :initform (cl:make-array 0 :element-type 'cl:string :initial-element ""))
   (serial_ports
    :reader serial_ports
    :initarg :serial_ports
    :type (cl:vector cl:string)
   :initform (cl:make-array 0 :element-type 'cl:string :initial-element ""))
   (stamp
    :reader stamp
    :initarg :stamp
    :type cl:real
    :initform 0))
)

(cl:defclass MotorNames (<MotorNames>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <MotorNames>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'MotorNames)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name robotica_msgs-msg:<MotorNames> is deprecated: use robotica_msgs-msg:MotorNames instead.")))

(cl:ensure-generic-function 'motor_names-val :lambda-list '(m))
(cl:defmethod motor_names-val ((m <MotorNames>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:motor_names-val is deprecated.  Use robotica_msgs-msg:motor_names instead.")
  (motor_names m))

(cl:ensure-generic-function 'serial_ports-val :lambda-list '(m))
(cl:defmethod serial_ports-val ((m <MotorNames>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:serial_ports-val is deprecated.  Use robotica_msgs-msg:serial_ports instead.")
  (serial_ports m))

(cl:ensure-generic-function 'stamp-val :lambda-list '(m))
(cl:defmethod stamp-val ((m <MotorNames>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:stamp-val is deprecated.  Use robotica_msgs-msg:stamp instead.")
  (stamp m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <MotorNames>) ostream)
  "Serializes a message object of type '<MotorNames>"
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'motor_names))))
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
   (cl:slot-value msg 'motor_names))
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'serial_ports))))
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
   (cl:slot-value msg 'serial_ports))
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
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <MotorNames>) istream)
  "Deserializes a message object of type '<MotorNames>"
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'motor_names) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'motor_names)))
    (cl:dotimes (i __ros_arr_len)
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:aref vals i) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:aref vals i) __ros_str_idx) (cl:code-char (cl:read-byte istream))))))))
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'serial_ports) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'serial_ports)))
    (cl:dotimes (i __ros_arr_len)
    (cl:let ((__ros_str_len 0))
      (cl:setf (cl:ldb (cl:byte 8 0) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) __ros_str_len) (cl:read-byte istream))
      (cl:setf (cl:aref vals i) (cl:make-string __ros_str_len))
      (cl:dotimes (__ros_str_idx __ros_str_len msg)
        (cl:setf (cl:char (cl:aref vals i) __ros_str_idx) (cl:code-char (cl:read-byte istream))))))))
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
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<MotorNames>)))
  "Returns string type for a message object of type '<MotorNames>"
  "robotica_msgs/MotorNames")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'MotorNames)))
  "Returns string type for a message object of type 'MotorNames"
  "robotica_msgs/MotorNames")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<MotorNames>)))
  "Returns md5sum for a message object of type '<MotorNames>"
  "4d2800ae35e1831ff78974745f5e168d")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'MotorNames)))
  "Returns md5sum for a message object of type 'MotorNames"
  "4d2800ae35e1831ff78974745f5e168d")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<MotorNames>)))
  "Returns full string definition for message of type '<MotorNames>"
  (cl:format cl:nil "# Motor Names Message~%# Contains the names/descriptions of all motors in the robot system~%~%# Array of motor names corresponding to Motor 1, Motor 2, etc.~%string[] motor_names~%~%# Array of serial ports corresponding to Motor 1, Motor 2, etc.~%string[] serial_ports~%~%# Timestamp~%time stamp~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'MotorNames)))
  "Returns full string definition for message of type 'MotorNames"
  (cl:format cl:nil "# Motor Names Message~%# Contains the names/descriptions of all motors in the robot system~%~%# Array of motor names corresponding to Motor 1, Motor 2, etc.~%string[] motor_names~%~%# Array of serial ports corresponding to Motor 1, Motor 2, etc.~%string[] serial_ports~%~%# Timestamp~%time stamp~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <MotorNames>))
  (cl:+ 0
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'motor_names) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 4 (cl:length ele))))
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'serial_ports) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 4 (cl:length ele))))
     8
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <MotorNames>))
  "Converts a ROS message object to a list"
  (cl:list 'MotorNames
    (cl:cons ':motor_names (motor_names msg))
    (cl:cons ':serial_ports (serial_ports msg))
    (cl:cons ':stamp (stamp msg))
))
