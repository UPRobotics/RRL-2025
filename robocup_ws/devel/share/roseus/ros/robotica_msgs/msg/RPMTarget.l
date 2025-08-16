;; Auto-generated. Do not edit!


(when (boundp 'robotica_msgs::RPMTarget)
  (if (not (find-package "ROBOTICA_MSGS"))
    (make-package "ROBOTICA_MSGS"))
  (shadow 'RPMTarget (find-package "ROBOTICA_MSGS")))
(unless (find-package "ROBOTICA_MSGS::RPMTARGET")
  (make-package "ROBOTICA_MSGS::RPMTARGET"))

(in-package "ROS")
;;//! \htmlinclude RPMTarget.msg.html


(defclass robotica_msgs::RPMTarget
  :super ros::object
  :slots (_mobility_target_rpm _flipper_target_rpm _lower_arm_target_rpm _upper_arm_target_rpm _mobility_axis_value _flipper_axis_value _lower_arm_axis_value _upper_arm_axis_value ))

(defmethod robotica_msgs::RPMTarget
  (:init
   (&key
    ((:mobility_target_rpm __mobility_target_rpm) 0.0)
    ((:flipper_target_rpm __flipper_target_rpm) 0.0)
    ((:lower_arm_target_rpm __lower_arm_target_rpm) 0.0)
    ((:upper_arm_target_rpm __upper_arm_target_rpm) 0.0)
    ((:mobility_axis_value __mobility_axis_value) 0.0)
    ((:flipper_axis_value __flipper_axis_value) 0.0)
    ((:lower_arm_axis_value __lower_arm_axis_value) 0.0)
    ((:upper_arm_axis_value __upper_arm_axis_value) 0.0)
    )
   (send-super :init)
   (setq _mobility_target_rpm (float __mobility_target_rpm))
   (setq _flipper_target_rpm (float __flipper_target_rpm))
   (setq _lower_arm_target_rpm (float __lower_arm_target_rpm))
   (setq _upper_arm_target_rpm (float __upper_arm_target_rpm))
   (setq _mobility_axis_value (float __mobility_axis_value))
   (setq _flipper_axis_value (float __flipper_axis_value))
   (setq _lower_arm_axis_value (float __lower_arm_axis_value))
   (setq _upper_arm_axis_value (float __upper_arm_axis_value))
   self)
  (:mobility_target_rpm
   (&optional __mobility_target_rpm)
   (if __mobility_target_rpm (setq _mobility_target_rpm __mobility_target_rpm)) _mobility_target_rpm)
  (:flipper_target_rpm
   (&optional __flipper_target_rpm)
   (if __flipper_target_rpm (setq _flipper_target_rpm __flipper_target_rpm)) _flipper_target_rpm)
  (:lower_arm_target_rpm
   (&optional __lower_arm_target_rpm)
   (if __lower_arm_target_rpm (setq _lower_arm_target_rpm __lower_arm_target_rpm)) _lower_arm_target_rpm)
  (:upper_arm_target_rpm
   (&optional __upper_arm_target_rpm)
   (if __upper_arm_target_rpm (setq _upper_arm_target_rpm __upper_arm_target_rpm)) _upper_arm_target_rpm)
  (:mobility_axis_value
   (&optional __mobility_axis_value)
   (if __mobility_axis_value (setq _mobility_axis_value __mobility_axis_value)) _mobility_axis_value)
  (:flipper_axis_value
   (&optional __flipper_axis_value)
   (if __flipper_axis_value (setq _flipper_axis_value __flipper_axis_value)) _flipper_axis_value)
  (:lower_arm_axis_value
   (&optional __lower_arm_axis_value)
   (if __lower_arm_axis_value (setq _lower_arm_axis_value __lower_arm_axis_value)) _lower_arm_axis_value)
  (:upper_arm_axis_value
   (&optional __upper_arm_axis_value)
   (if __upper_arm_axis_value (setq _upper_arm_axis_value __upper_arm_axis_value)) _upper_arm_axis_value)
  (:serialization-length
   ()
   (+
    ;; float32 _mobility_target_rpm
    4
    ;; float32 _flipper_target_rpm
    4
    ;; float32 _lower_arm_target_rpm
    4
    ;; float32 _upper_arm_target_rpm
    4
    ;; float32 _mobility_axis_value
    4
    ;; float32 _flipper_axis_value
    4
    ;; float32 _lower_arm_axis_value
    4
    ;; float32 _upper_arm_axis_value
    4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float32 _mobility_target_rpm
       (sys::poke _mobility_target_rpm (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _flipper_target_rpm
       (sys::poke _flipper_target_rpm (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _lower_arm_target_rpm
       (sys::poke _lower_arm_target_rpm (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _upper_arm_target_rpm
       (sys::poke _upper_arm_target_rpm (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _mobility_axis_value
       (sys::poke _mobility_axis_value (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _flipper_axis_value
       (sys::poke _flipper_axis_value (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _lower_arm_axis_value
       (sys::poke _lower_arm_axis_value (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32 _upper_arm_axis_value
       (sys::poke _upper_arm_axis_value (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float32 _mobility_target_rpm
     (setq _mobility_target_rpm (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _flipper_target_rpm
     (setq _flipper_target_rpm (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _lower_arm_target_rpm
     (setq _lower_arm_target_rpm (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _upper_arm_target_rpm
     (setq _upper_arm_target_rpm (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _mobility_axis_value
     (setq _mobility_axis_value (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _flipper_axis_value
     (setq _flipper_axis_value (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _lower_arm_axis_value
     (setq _lower_arm_axis_value (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32 _upper_arm_axis_value
     (setq _upper_arm_axis_value (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;;
   self)
  )

(setf (get robotica_msgs::RPMTarget :md5sum-) "c9be8add4a9bb1a481abfecee6e5f533")
(setf (get robotica_msgs::RPMTarget :datatype-) "robotica_msgs/RPMTarget")
(setf (get robotica_msgs::RPMTarget :definition-)
      "# RPM targets for different motor groups
float32 mobility_target_rpm
float32 flipper_target_rpm
float32 lower_arm_target_rpm
float32 upper_arm_target_rpm

# Controller input values (for reference)
float32 mobility_axis_value
float32 flipper_axis_value
float32 lower_arm_axis_value
float32 upper_arm_axis_value
")



(provide :robotica_msgs/RPMTarget "c9be8add4a9bb1a481abfecee6e5f533")


