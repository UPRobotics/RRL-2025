;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::RPMLimits)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'RPMLimits (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::RPMLIMITS")
  (make-package "ROBOTICA_MSGS::RPMLIMITS"))

(in-package "ROS")
;;//! \htmlinclude RPMLimits.msg.html


(defclass robotica_msgs::RPMLimits
  :super ros::object
  :slots (_mobility_max_rpm _flipper_max_rpm _lower_arm_max_rpm _upper_arm_max_rpm ))

(defmethod robotica_msgs::RPMLimits
  (:init
   (&key
    ((:mobility_max_rpm __mobility_max_rpm) 0.0)
    ((:flipper_max_rpm __flipper_max_rpm) 0.0)
    ((:lower_arm_max_rpm __lower_arm_max_rpm) 0.0)
    ((:upper_arm_max_rpm __upper_arm_max_rpm) 0.0)
    )
   (send-super :init)
   (setq _mobility_max_rpm (float __mobility_max_rpm))
   (setq _flipper_max_rpm (float __flipper_max_rpm))
   (setq _lower_arm_max_rpm (float __lower_arm_max_rpm))
   (setq _upper_arm_max_rpm (float __upper_arm_max_rpm))
   self)
  (:mobility_max_rpm
   (&optional __mobility_max_rpm)
   (if __mobility_max_rpm (setq _mobility_max_rpm __mobility_max_rpm)) _mobility_max_rpm)
  (:flipper_max_rpm
   (&optional __flipper_max_rpm)
   (if __flipper_max_rpm (setq _flipper_max_rpm __flipper_max_rpm)) _flipper_max_rpm)
  (:lower_arm_max_rpm
   (&optional __lower_arm_max_rpm)
   (if __lower_arm_max_rpm (setq _lower_arm_max_rpm __lower_arm_max_rpm)) _lower_arm_max_rpm)
  (:upper_arm_max_rpm
   (&optional __upper_arm_max_rpm)
   (if __upper_arm_max_rpm (setq _upper_arm_max_rpm __upper_arm_max_rpm)) _upper_arm_max_rpm)
  (:serialization-length
   ()
   (+
    ;; float32 _mobility_max_rpm
    4
    ;; float32 _flipper_max_rpm
    4
    ;; float32 _lower_arm_max_rpm
    4
    ;; float32 _upper_arm_max_rpm
    4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float32 _mobility_max_rpm
       (sys::poke _mobility_max_rpm (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _flipper_max_rpm
       (sys::poke _flipper_max_rpm (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _lower_arm_max_rpm
       (sys::poke _lower_arm_max_rpm (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _upper_arm_max_rpm
       (sys::poke _upper_arm_max_rpm (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float32 _mobility_max_rpm
     (setq _mobility_max_rpm (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _flipper_max_rpm
     (setq _flipper_max_rpm (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _lower_arm_max_rpm
     (setq _lower_arm_max_rpm (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _upper_arm_max_rpm
     (setq _upper_arm_max_rpm (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get robotica_msgs::RPMLimits :md5sum-) "19b0fd6ff70537dd14f005570225bef3")
(setf (get robotica_msgs::RPMLimits :datatype-) "robotica_msgs/RPMLimits")
(setf (get robotica_msgs::RPMLimits :definition-)
      "# RPM limits for different motor groups
float32 mobility_max_rpm
float32 flipper_max_rpm
float32 lower_arm_max_rpm
float32 upper_arm_max_rpm

")



(provide :robotica_msgs/RPMLimits "19b0fd6ff70537dd14f005570225bef3")


