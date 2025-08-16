; Auto-generated. Do not edit!


(cl:in-package robotica_msgs-msg)


;//! \htmlinclude MotorConnectionStatus.msg.html

(cl:defclass <MotorConnectionStatus> (roslisp-msg-protocol:ros-message)
  ((motor_names
    :reader motor_names
    :initarg :motor_names
    :type (cl:vector cl:string)
   :initform (cl:make-array 0 :element-type 'cl:string :initial-element ""))
   (connection_status
    :reader connection_status
    :initarg :connection_status
    :type (cl:vector cl:boolean)
   :initform (cl:make-array 0 :element-type 'cl:boolean :initial-element cl:nil))
   (last_seen
    :reader last_seen
    :initarg :last_seen
    :type (cl:vector cl:string)
   :initform (cl:make-array 0 :element-type 'cl:string :initial-element ""))
   (stamp
    :reader stamp
    :initarg :stamp
    :type cl:real
    :initform 0))
)

(cl:defclass MotorConnectionStatus (<MotorConnectionStatus>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <MotorConnectionStatus>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'MotorConnectionStatus)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name robotica_msgs-msg:<MotorConnectionStatus> is deprecated: use robotica_msgs-msg:MotorConnectionStatus instead.")))

(cl:ensure-generic-function 'motor_names-val :lambda-list '(m))
(cl:defmethod motor_names-val ((m <MotorConnectionStatus>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:motor_names-val is deprecated.  Use robotica_msgs-msg:motor_names instead.")
  (motor_names m))

(cl:ensure-generic-function 'connection_status-val :lambda-list '(m))
(cl:defmethod connection_status-val ((m <MotorConnectionStatus>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:connection_status-val is deprecated.  Use robotica_msgs-msg:connection_status instead.")
  (connection_status m))

(cl:ensure-generic-function 'last_seen-val :lambda-list '(m))
(cl:defmethod last_seen-val ((m <MotorConnectionStatus>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:last_seen-val is deprecated.  Use robotica_msgs-msg:last_seen instead.")
  (last_seen m))

(cl:ensure-generic-function 'stamp-val :lambda-list '(m))
(cl:defmethod stamp-val ((m <MotorConnectionStatus>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader robotica_msgs-msg:stamp-val is deprecated.  Use robotica_msgs-msg:stamp instead.")
  (stamp m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <MotorConnectionStatus>) ostream)
  "Serializes a message object of type '<MotorConnectionStatus>"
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
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'connection_status))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:if ele 1 0)) ostream))
   (cl:slot-value msg 'connection_status))
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'last_seen))))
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
   (cl:slot-value msg 'last_seen))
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
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <MotorConnectionStatus>) istream)
  "Deserializes a message object of type '<MotorConnectionStatus>"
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
  (cl:setf (cl:slot-value msg 'connection_status) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'connection_status)))
    (cl:dotimes (i __ros_arr_len)
    (cl:setf (cl:aref vals i) (cl:not (cl:zerop (cl:read-byte istream)))))))
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'last_seen) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'last_seen)))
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
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<MotorConnectionStatus>)))
  "Returns string type for a message object of type '<MotorConnectionStatus>"
  "robotica_msgs/MotorConnectionStatus")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'MotorConnectionStatus)))
  "Returns string type for a message object of type 'MotorConnectionStatus"
  "robotica_msgs/MotorConnectionStatus")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<MotorConnectionStatus>)))
  "Returns md5sum for a message object of type '<MotorConnectionStatus>"
  "74e668a1b6b8fe5fb345fb4b54315e6f")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'MotorConnectionStatus)))
  "Returns md5sum for a message object of type 'MotorConnectionStatus"
  "74e668a1b6b8fe5fb345fb4b54315e6f")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<MotorConnectionStatus>)))
  "Returns full string definition for message of type '<MotorConnectionStatus>"
  (cl:format cl:nil "# Motor Connection Status Message~%# Contains the connection status for each motor~%~%string[] motor_names           # Names of the motors~%bool[] connection_status       # True if connected, False if disconnected~%string[] last_seen            # Timestamp of last successful communication~%time stamp                    # Message timestamp~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'MotorConnectionStatus)))
  "Returns full string definition for message of type 'MotorConnectionStatus"
  (cl:format cl:nil "# Motor Connection Status Message~%# Contains the connection status for each motor~%~%string[] motor_names           # Names of the motors~%bool[] connection_status       # True if connected, False if disconnected~%string[] last_seen            # Timestamp of last successful communication~%time stamp                    # Message timestamp~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <MotorConnectionStatus>))
  (cl:+ 0
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'motor_names) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 4 (cl:length ele))))
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'connection_status) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 1)))
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'last_seen) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ 4 (cl:length ele))))
     8
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <MotorConnectionStatus>))
  "Converts a ROS message object to a list"
  (cl:list 'MotorConnectionStatus
    (cl:cons ':motor_names (motor_names msg))
    (cl:cons ':connection_status (connection_status msg))
    (cl:cons ':last_seen (last_seen msg))
    (cl:cons ':stamp (stamp msg))
))
