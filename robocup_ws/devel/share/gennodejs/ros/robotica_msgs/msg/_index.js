
"use strict";

let RPMTarget = require('./RPMTarget.js');
let MotorTargets = require('./MotorTargets.js');
let ControlState = require('./ControlState.js');
let RPMLimits = require('./RPMLimits.js');
let MotorControlModes = require('./MotorControlModes.js');
let Data = require('./Data.js');
let IndividualMotorTest = require('./IndividualMotorTest.js');
let RobotStatus = require('./RobotStatus.js');
let MotorConnectionStatus = require('./MotorConnectionStatus.js');
let MotorNames = require('./MotorNames.js');
let MotorInversion = require('./MotorInversion.js');
let IndividualMotorLimits = require('./IndividualMotorLimits.js');

module.exports = {
  RPMTarget: RPMTarget,
  MotorTargets: MotorTargets,
  ControlState: ControlState,
  RPMLimits: RPMLimits,
  MotorControlModes: MotorControlModes,
  Data: Data,
  IndividualMotorTest: IndividualMotorTest,
  RobotStatus: RobotStatus,
  MotorConnectionStatus: MotorConnectionStatus,
  MotorNames: MotorNames,
  MotorInversion: MotorInversion,
  IndividualMotorLimits: IndividualMotorLimits,
};
