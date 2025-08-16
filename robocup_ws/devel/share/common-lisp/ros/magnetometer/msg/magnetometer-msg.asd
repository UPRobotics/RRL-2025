
(cl:in-package :asdf)

(defsystem "magnetometer-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :std_msgs-msg
)
  :components ((:file "_package")
    (:file "MagnetometerData" :depends-on ("_package_MagnetometerData"))
    (:file "_package_MagnetometerData" :depends-on ("_package"))
  ))