;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::MotorTargets)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'MotorTargets (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::MOTORTARGETS")
  (make-package "ROBOTICA_MSGS::MOTORTARGETS"))

(in-package "ROS")
;;//! \htmlinclude MotorTargets.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass robotica_msgs::MotorTargets
  :super ros::object
  :slots (_target_rpm _target_duty_cycle _controller_inputs _header ))

(defmethod robotica_msgs::MotorTargets
  (:init
   (&key
    ((:target_rpm __target_rpm) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:target_duty_cycle __target_duty_cycle) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:controller_inputs __controller_inputs) (let (r) (dotimes (i 0) (push "" r)) r))
    ((:header __header) (instance std_msgs::Header :init))
    )
   (send-super :init)
   (setq _target_rpm __target_rpm)
   (setq _target_duty_cycle __target_duty_cycle)
   (setq _controller_inputs __controller_inputs)
   (setq _header __header)
   self)
  (:target_rpm
   (&optional __target_rpm)
   (if __target_rpm (setq _target_rpm __target_rpm)) _target_rpm)
  (:target_duty_cycle
   (&optional __target_duty_cycle)
   (if __target_duty_cycle (setq _target_duty_cycle __target_duty_cycle)) _target_duty_cycle)
  (:controller_inputs
   (&optional __controller_inputs)
   (if __controller_inputs (setq _controller_inputs __controller_inputs)) _controller_inputs)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:serialization-length
   ()
   (+
    ;; float32[] _target_rpm
    (* 4    (length _target_rpm)) 4
    ;; float32[] _target_duty_cycle
    (* 4    (length _target_duty_cycle)) 4
    ;; string[] _controller_inputs
    (apply #'+ (mapcar #'(lambda (x) (+ 4 (length x))) _controller_inputs)) 4
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float32[] _target_rpm
     (write-long (length _target_rpm) s)
     (dotimes (i (length _target_rpm))
       (sys::poke (elt _target_rpm i) (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
       )
     ;; float32[] _target_duty_cycle
     (write-long (length _target_duty_cycle) s)
     (dotimes (i (length _target_duty_cycle))
       (sys::poke (elt _target_duty_cycle i) (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
       )
     ;; string[] _controller_inputs
     (write-long (length _controller_inputs) s)
     (dolist (elem _controller_inputs)
       (write-long (length elem) s) (princ elem s)
       )
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float32[] _target_rpm
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _target_rpm (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _target_rpm i) (sys::peek buf ptr- :float)) (incf ptr- 4)
     ))
   ;; float32[] _target_duty_cycle
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _target_duty_cycle (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _target_duty_cycle i) (sys::peek buf ptr- :float)) (incf ptr- 4)
     ))
   ;; string[] _controller_inputs
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _controller_inputs (make-list n))
     (dotimes (i n)
     (let (n) (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4) (setf (elt _controller_inputs i) (subseq buf ptr- (+ ptr- n))) (incf ptr- n))
     ))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;;
   self)
  )

(setf (get robotica_msgs::MotorTargets :md5sum-) "9259e93fea4e8401d367274b238090ed")
(setf (get robotica_msgs::MotorTargets :datatype-) "robotica_msgs/MotorTargets")
(setf (get robotica_msgs::MotorTargets :definition-)
      "# Motor target values for all motors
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

")



(provide :robotica_msgs/MotorTargets "9259e93fea4e8401d367274b238090ed")


