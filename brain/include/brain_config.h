#pragma once

#include <string>
#include <ostream>

#include "types.h"
#include "utils/math.h"
#include "RoboCupGameControlData.h"


using namespace std;

/**
 * 存储 Brain 需要的一些配置值，这些值应该是初始化就确认好了，在机器人决策过程中只读不改的
 * 需要在决策过程中变化的值，应该放到 BrainData 中
 * 注意：
 * 1、配置文件会从 config/config.yaml 中读取
 * 2、如果存在 config/config_local.yaml，将会覆盖 config/config.yaml 的值
 * 
 */
class BrainConfig
{
public:
    int teamId;
    int playerId;
    string fieldType;
    string playerRole;

    // Substitution support: when a robot subs in for another, set this to the
    // tactical slot it's taking over (e.g. sub with playerId=7 replacing the
    // ID 4 robot sets tacticalSlotId=4). Used by GoToReadyPosition's 5v5
    // ID-hardcoded switch so the sub lines up in the correct formation slot.
    // Leave at -1 (or 0/out-of-range) to use the robot's real playerId.
    // NOT used for GameController identity, comms, or penalty tracking —
    // playerId must stay unique on the team for those.
    int tacticalSlotId = -1;

    int effectiveSlotId() const {
        return (tacticalSlotId > 0 && tacticalSlotId <= 5) ? tacticalSlotId : playerId;
    }

    
    double robotHeight;        
    double robotOdomFactor;    
    double vxFactor;            
    double yawOffset;         

    bool enableCom;

    // Team-message rate configuration. These values are fixed at startup;
    // the current GameController budget belongs in BrainData.
    int teamMsgPlayIntervalMs = 400;
    int teamMsgNonplayIntervalMs = 5000;
    bool dynamicTeamMsgRateEnabled = false;
    int dynamicTeamMsgReserveBudget = 300;
    int dynamicTeamMsgMaxIntervalMs = 3000;

    bool rerunLogEnableTCP;    
    string rerunLogServerIP;    
    bool rerunLogEnableFile;    
    string rerunLogLogDir;     
    double rerunLogMaxFileMins;         

    int rerunLogImgInterval;   
    
    string treeFilePath;       

    FieldDimensions fieldDimensions; 
    vector<FieldLine> mapLines;       
    vector<MapMarking> mapMarkings;   
    
    int numOfPlayers = 2;           

    double collisionThreshold;       
    double safeDistance;              
    double avoidSecs;                


    double camPixX = 1280;
    double camPixY = 720;


    double camAngleX = deg2rad(90);
    double camAngleY = deg2rad(65);

    double camfx = 643.898;
    double camfy = 643.216;
    double camcx = 649.038;
    double camcy = 357.21;

    Eigen::Matrix4d camToHead;

    double headYawLimitLeft = 1.1;
    double headYawLimitRight = -1.1;
    double headPitchLimitUp = 0.18; 
    double vxLimit = 0.8;
    double vyLimit = 0.4;
    double vthetaLimit = 1.0;

    double safeDist = 5.0;                  
    double goalPostMargin = 0.4;
    double goalPostMarginForTouch = 0.1; 
    double ballConfidenceThreshold;        
    bool treatPersonAsRobot = false;    
    double ballOutThreshold = 0.25;       
    double tmBallDistThreshold = 4.0;      
    bool limitNearBallSpeed = true;        
    double nearBallSpeedLimit = 0.2;      
    double nearBallRange = 3.0;
    double goalLinePushZoneDepth = 0.5;
    bool defenderCloseChase = true;
    bool defenderFarChase = false;
    double defenderChaseMaxRange = 2.5;

    // Jersey-color mapping is observation-only until apply_to_behavior is enabled.
    bool teamColorMappingEnable = true;
    bool teamColorApplyToBehavior = false;
    bool teamColorUseManualOverride = false;
    string manualFieldPlayerColor = "";
    string manualGoalkeeperColor = "";

    bool highPressEnable = false;
    double opponentPossessionDistance = 1.0; // legacy alias for acquire distance
    double opponentPossessionAcquireDistance = 1.0;
    double opponentPossessionReleaseDistance = 1.5;
    double opponentPossessionObservationTimeoutMsec = 1000.0; // legacy, unused by Schmitt-trigger high press
    double highPressVxLimit = 1.8;
    double highPressAttackAccel = 1000.0;
    double highPressBrakeDecel = 3.0;

    int pfMinMarkerCnt = 5;
    double pfMaxResidual = 0.3;

    bool soundEnable = false;
    string soundPack = "espeak";

    bool whistleEnable = false;
    string whistleTopic = "/whistle_detection/detected";
    double whistleMemoryMsecs = 2000.0;
    bool whistleOverrideGameController = true;
    bool whistlePlaySound = false;

    // Set-play early PassKick (before GC secondary_time == 0). See docs/setplay_early_kick_rollback.md
    bool setPlayEarlyKickEnable = false;
    double setPlayDurationSec = 45.0;
    double setPlayForceAfterRatio = 0.85;
    double setPlayMinPrepareSec = 3.0;
    double setPlayStableMsec = 500.0;
    double setPlayMaxBallRange = 0.55;
    double setPlayMinBallX = 0.0;
    double setPlayMaxBallX = 0.45;
    double setPlayMaxAbsYError = 0.35;
    double setPlayMaxAbsYaw = 0.50;
    double setPlayMaxKickDirError = 0.60;
    bool setPlayRequireGoalAlignment = true;

    void calcMapLines();
    void calcMapMarkings();

    void handle();
    
    void print(ostream &os);
};
