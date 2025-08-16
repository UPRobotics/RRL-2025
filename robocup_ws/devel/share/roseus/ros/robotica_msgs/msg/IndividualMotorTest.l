;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::IndividualMotorTest)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'IndividualMotorTest (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::INDIVIDUALMOTORTEST")
  (make-package "ROBOTICA_MSGS::INDIVIDUALMOTORTEST"))

(in-package "ROS")
;;//! \htmlinclude IndividualMotorTest.msg.html


(defclass robotica_msgs::IndividualMotorTest
  :super ros::object
  :slots (_motor_index _control_mode _target_value _enable ))

(defmethod robotica_msgs::IndividualMotorTest
  (:init
   (&key
    ((:motor_index __motor_index) 0)
    ((:control_mode __control_mode) 0)
    ((:target_value __target_value) 0.0)
    ((:enable __enable) nil)
    )
   (send-super :init)
   (setq _motor_index (round __motor_index))
   (setq _control_mode (round __control_mode))
   (setq _target_value (float __target_value))
   (setq _enable __enable)
   self)
  (:motor_index
   (&optional __motor_index)
   (if __motor_index (setq _motor_index __motor_index)) _motor_index)
  (:control_mode
   (&optional __control_mode)
   (if __control_mode (setq _control_mode __control_mode)) _control_mode)
  (:target_value
   (&optional __target_value)
   (if __target_value (setq _target_value __target_value)) _target_value)
  (:enable
   (&optional (__enable :null))
   (if (not (eq __enable :null)) (setq _enable __enable)) _enable)
  (:serialization-length
   ()
   (+
    ;; int32 _motor_index
    4
    ;; int32 _control_mode
    4
    ;; float32 _target_value
    4
    ;; bool _enable
    1
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; int32 _motor_index
       (write-long _motor_index s)
     ;; int32 _control_mode
       (write-long _control_mode s)
     ;; float32 _target_value
       (sys::poke _target_value (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; bool _enable
       (if _enable (write-byte -1 s) (write-byte 0 s))
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; int32 _motor_index
     (setq _motor_index (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; int32 _control_mode
     (setq _control_mode (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; float32 _target_value
     (setq _target_value (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; bool _enable
     (setq _enable (not (= 0 (sys::peek buf ptr- :char)))) (incf ptr- 1)
   ;;
   self)
  )

(setf (get robotica_msgs::IndividualMotorTest :md5sum-) "1525e60fe016389b6edcf6f97a4f9fa3")
(setf (get robotica_msgs::IndividualMotorTest :datatype-) "robotica_msgs/IndividualMotorTest")
(setf (get robotica_msgs::IndividualMotorTest :definition-)
      "# Individual motor test command
# Used to test individual motors with specific RPM or duty cycle values

# Motor index (0-9 for 10 motors)
int32 motor_index

# Control mode: 0 = RPM, 1 = Duty Cycle
int32 control_mode

# Target value (RPM if control_mode=0, duty cycle -1.0 to 1.0 if control_mode=1)
float32 target_value

# Enable/disable the motor (true = start sending commands, false = stop)
bool enable

")



(provide :robotica_msgs/IndividualMotorTest "1525e60fe016389b6edcf6f97a4f9fa3")


