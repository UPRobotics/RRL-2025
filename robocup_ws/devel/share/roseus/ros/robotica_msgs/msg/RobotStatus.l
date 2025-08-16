;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::RobotStatus)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'RobotStatus (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::ROBOTSTATUS")
  (make-package "ROBOTICA_MSGS::ROBOTSTATUS"))

(in-package "ROS")
;;//! \htmlinclude RobotStatus.msg.html


(intern "*MOVEMENT_MODE*" (find-package "ROBOTICA_MSGS::ROBOTSTATUS"))
(shadow '*MOVEMENT_MODE* (find-package "ROBOTICA_MSGS::ROBOTSTATUS"))
(defconstant robotica_msgs::RobotStatus::*MOVEMENT_MODE* 0)
(intern "*ARM_MODE*" (find-package "ROBOTICA_MSGS::ROBOTSTATUS"))
(shadow '*ARM_MODE* (find-package "ROBOTICA_MSGS::ROBOTSTATUS"))
(defconstant robotica_msgs::RobotStatus::*ARM_MODE* 1)

(defun robotica_msgs::RobotStatus-to-symbol (const)
  (cond
        ((= const 0) 'robotica_msgs::RobotStatus::*MOVEMENT_MODE*)
        ((= const 1) 'robotica_msgs::RobotStatus::*ARM_MODE*)
        (t nil)))

(defclass robotica_msgs::RobotStatus
  :super ros::object
  :slots (_control_mode _stamp ))

(defmethod robotica_msgs::RobotStatus
  (:init
   (&key
    ((:control_mode __control_mode) 0)
    ((:stamp __stamp) (instance ros::time :init))
    )
   (send-super :init)
   (setq _control_mode (round __control_mode))
   (setq _stamp __stamp)
   self)
  (:control_mode
   (&optional __control_mode)
   (if __control_mode (setq _control_mode __control_mode)) _control_mode)
  (:stamp
   (&optional __stamp)
   (if __stamp (setq _stamp __stamp)) _stamp)
  (:serialization-length
   ()
   (+
    ;; uint8 _control_mode
    1
    ;; time _stamp
    8
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; uint8 _control_mode
       (write-byte _control_mode s)
     ;; time _stamp
       (write-long (send _stamp :sec) s) (write-long (send _stamp :nsec) s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; uint8 _control_mode
     (setq _control_mode (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;; time _stamp
     (send _stamp :sec (sys::peek buf ptr- :integer)) (incf ptr- 4)  (send _stamp :nsec (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get robotica_msgs::RobotStatus :md5sum-) "fbd4e7f93288909708ba90f57c011623")
(setf (get robotica_msgs::RobotStatus :datatype-) "robotica_msgs/RobotStatus")
(setf (get robotica_msgs::RobotStatus :definition-)
      "# Robot Status Message
# Represents the current state of the robot control system

# Control mode
uint8 MOVEMENT_MODE = 0
uint8 ARM_MODE = 1
uint8 control_mode

# Timestamp
time stamp

")



(provide :robotica_msgs/RobotStatus "fbd4e7f93288909708ba90f57c011623")


