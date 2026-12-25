#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>
#include "brain_tree.h"
#include "locator.h"
#include "brain.h"
#include "utils/math.h"
#include "utils/print.h"
#include "utils/misc.h"
#include "locator.h"
#include "std_msgs/msg/string.hpp"
#include <ios>
#include <vector>
#include <algorithm>
#include <numeric>
#include <limits>

/**
 * 这里使用宏定义来缩减 RegisterBuilder _的代码量
 * REGISTER_BUILDER(Test) 展开后的效果是
 * factory.registerBuilder<Test>(  \
 *      "Test",                    \
 *     [this](const string& name, const NodeConfig& config) { return make_unique<Test>(name, config, brain); });
 */
#define REGISTER_BUILDER(Name)     \
    factory.registerBuilder<Name>( \
        #Name,                     \
        [this](const string &name, const NodeConfig &config) { return make_unique<Name>(name, config, brain); });

namespace {

string readFileToString(const string &path)
{
    std::ifstream ifs(path);
    if (!ifs)
        return {};
    std::stringstream ss;
    ss << ifs.rdbuf();
    return ss.str();
}
bool treeXmlStartsWithRoot(string s)
{
    while (true) {
        size_t p = s.find_first_not_of(" \t\n\r");
        if (p == string::npos)
            return false;
        s = s.substr(p);
        if (s.size() >= 3 && static_cast<unsigned char>(s[0]) == 0xEF && static_cast<unsigned char>(s[1]) == 0xBB
            && static_cast<unsigned char>(s[2]) == 0xBF) {
            s = s.substr(3);
            continue;
        }
        if (s.rfind("<?xml", 0) == 0) {
            size_t end = s.find("?>");
            if (end == string::npos)
                return false;
            s = s.substr(end + 2);
            continue;
        }
        // ADD THIS BLOCK:
        if (s.rfind("<!--", 0) == 0) {
            size_t end = s.find("-->");
            if (end == string::npos)
                return false;
            s = s.substr(end + 3);
            continue;
        }
        return s.rfind("<root", 0) == 0;
    }
}
/**
 * BehaviorTree.CPP requires a document with <root BTCPP_format="4"> and a <BehaviorTree ID="MainTree">.
 * If the file is a fragment (e.g. velocity_kick.xml starting with ReactiveSequence), wrap it at load time
 * so users can keep experiment XML minimal.
 */
string resolveBehaviorTreeFilePath(const string &treeFilePath)
{
    namespace fs = std::filesystem;
    string raw = readFileToString(treeFilePath);
    if (raw.empty() || treeXmlStartsWithRoot(raw))
        return treeFilePath;

    fs::path orig(treeFilePath);
    fs::path wrapped = orig.parent_path() / (orig.stem().string() + "._bt_wrapped_.xml");

    std::ofstream ofs(wrapped.string());
    if (!ofs)
        return treeFilePath;

    ofs << "<root BTCPP_format=\"4\">\n";
    ofs << "  <include path=\"./subtrees/subtree_cam_find_and_track_ball.xml\" />\n";
    ofs << "  <BehaviorTree ID=\"MainTree\">\n";
    ofs << "    <Sequence name=\"root\">\n";
    ofs << raw;
    if (!raw.empty() && raw.back() != '\n')
        ofs << '\n';
    ofs << "    </Sequence>\n";
    ofs << "  </BehaviorTree>\n";
    ofs << "</root>\n";
    ofs.close();

    return wrapped.string();
}

bool isPassDecision(const string &decision)
{
    return decision == "pass" || decision == "pass_adjust" || decision == "go_long";
}

bool isHighPressEligible(Brain *brain)
{
    return brain->tree->getEntry<bool>("high_press_enabled") &&
           brain->tree->getEntry<bool>("is_lead") &&
           brain->tree->getEntry<string>("player_role") != "goal_keeper";
}

double updateHighPressFilteredVxLimit(Brain *brain, double normalVxLimit)
{
    const auto now = brain->get_clock()->now();
    if (!isHighPressEligible(brain)) {
        brain->data->highPressSmoothedVxLimit = normalVxLimit;
        brain->data->lastHighPressSlewUpdateTime = now;
        return normalVxLimit;
    }

    const bool opponentPossession = brain->tree->getEntry<bool>("high_press_opponent_possession");
    const double aggressiveVxLimit = std::max(normalVxLimit, brain->tree->getEntry<double>("high_press_vx_limit"));
    // USE THIS FOR TESTING IF HIGH PRESSING WORKS BY SETTING THE AGGRESSIVE VX LIMIT TO 0.5 AND THE NORMAL VX LIMIT TO 2.0
    // const double aggressiveVxLimit = std::min(normalVxLimit, brain->tree->getEntry<double>("high_press_vx_limit"));
    const double targetVxLimit = opponentPossession ? aggressiveVxLimit : normalVxLimit;

    double currentVxLimit = brain->data->highPressSmoothedVxLimit;
    if (currentVxLimit < 0.0) {
        currentVxLimit = normalVxLimit;
    }

    double dt = 0.01;
    if (brain->data->lastHighPressSlewUpdateTime.nanoseconds() > 0) {
        dt = static_cast<double>((now - brain->data->lastHighPressSlewUpdateTime).nanoseconds()) * 1e-9;
        dt = std::clamp(dt, 0.0, 0.2);
    }

    double nextVxLimit = currentVxLimit;
    if (targetVxLimit > currentVxLimit) {
        const double accelAttack = brain->config->highPressAttackAccel;
        if (!std::isfinite(accelAttack) || accelAttack <= 0.0) {
            nextVxLimit = targetVxLimit;
        } else {
            nextVxLimit = std::min(targetVxLimit, currentVxLimit + accelAttack * dt);
        }
    } else if (targetVxLimit < currentVxLimit) {
        const double brakeDecel = std::max(0.0, brain->config->highPressBrakeDecel);
        if (brakeDecel <= 0.0) {
            nextVxLimit = targetVxLimit;
        } else {
            nextVxLimit = std::max(targetVxLimit, currentVxLimit - brakeDecel * dt);
        }
    }

    brain->data->highPressSmoothedVxLimit = nextVxLimit;
    brain->data->lastHighPressSlewUpdateTime = now;
    return nextVxLimit;
}

void clearOutgoingPass(Brain *brain, const string &reason = "")
{
    const bool wasActive = brain->tree->getEntry<bool>("pass_active");
    const int receiverId = brain->tree->getEntry<int>("pass_receiver_id");

    brain->tree->setEntry<bool>("pass_active", false);
    brain->tree->setEntry<int>("pass_receiver_id", -1);
    brain->tree->setEntry<double>("pass_speed_limit", 0.8);

    if (wasActive) {
        const string msg = format(
            "PASS_DEACTIVATED receiver=%d reason=%s",
            receiverId, reason.c_str()
        );
        prtDebug(msg, YELLOW_CODE);

        brain->log->setTimeNow();
        brain->log->log("debug/pass_plan", rerun::TextLog(msg));
        brain->log->logToScreen(
            "tree/Pass",
            format("PASS DEACTIVATED receiver=%d reason=%s", receiverId, reason.c_str()),
            0xFF8800FF
        );
    }
}

int choosePassReceiverId(Brain *brain)
{
    const int selfIdx = brain->config->playerId - 1;
    int receiverIdx = -1;
    double bestX = -std::numeric_limits<double>::infinity();

    for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
        if (i == selfIdx) continue;
        if (brain->data->penalty[i] != PENALTY_NONE) continue;

        const auto &status = brain->data->tmStatus[i];
        if (!status.isAlive || status.role != "striker") continue;

        if (status.robotPoseToField.x > bestX) {
            bestX = status.robotPoseToField.x;
            receiverIdx = i;
        }
    }

    return receiverIdx >= 0 ? receiverIdx + 1 : -1;
}

int countPressureRobotsNearBall(Brain *brain, double radius)
{
    int count = 0;
    const auto ball = brain->data->ball.posToField;
    for (const auto &robot : brain->data->getRobots()) {
        if (norm(robot.posToField.x - ball.x, robot.posToField.y - ball.y) <= radius) {
            count++;
        }
    }
    return count;
}

bool passLaneIsClear(const vector<GameObject> &robots, const Point &ball, const Point2D &target, double laneClearance, double targetClearance)
{
    Line lane{ball.x, ball.y, target.x, target.y};
    for (const auto &robot : robots) {
        Point2D p{robot.posToField.x, robot.posToField.y};
        if (norm(p.x - target.x, p.y - target.y) < targetClearance) return false;
        if (pointMinDistToLine(p, lane) < laneClearance) return false;
    }
    return true;
}

bool loadIncomingPassForMe(Brain *brain)
{
    const int selfId = brain->config->playerId;
    int bestSeq = -1;
    int bestIdx = -1;

    for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
        if (i == selfId - 1) continue;

        const auto &status = brain->data->tmStatus[i];
        if (!status.isAlive || !status.passActive) continue;
        if (status.passReceiverId != selfId) continue;
        if (brain->msecsSince(status.timeLastCom) > 5000.0) continue;

        if (status.passSeq > bestSeq) {
            bestSeq = status.passSeq;
            bestIdx = i;
        }
    }

    if (bestIdx < 0) return false;

    const auto &status = brain->data->tmStatus[bestIdx];
    const auto target = status.passTargetToField;
    const auto senderBall = status.ballPosToField;
    double theta = atan2(senderBall.y - target.y, senderBall.x - target.x);

    brain->tree->setEntry<double>("pass_target_x", target.x);
    brain->tree->setEntry<double>("pass_target_y", target.y);
    brain->tree->setEntry<double>("pass_target_theta", theta);
    brain->tree->setEntry<double>("pass_speed_limit", status.passSpeedLimit);
    return true;
}

double calcPassSpeed(const Point &ball, const Point2D &target, double speedMin, double speedMax)
{
    const double forwardDist = max(0.0, target.x - ball.x);
    const double lateralDist = fabs(target.y - ball.y);
    double speed = 0.6346 + 0.0529 * lateralDist + 0.1507 * forwardDist;
    return cap(speed, speedMax, speedMin);
}

} // namespace

void BrainTree::init()
{
    BehaviorTreeFactory factory;

    // Action Nodes
    REGISTER_BUILDER(RobotFindBall)
    REGISTER_BUILDER(Chase)
    REGISTER_BUILDER(SimpleChase)
    REGISTER_BUILDER(Adjust)
    REGISTER_BUILDER(Kick)
    REGISTER_BUILDER(KickLeg)
    REGISTER_BUILDER(PassKick)
    REGISTER_BUILDER(StandStill)
    REGISTER_BUILDER(CalcKickDir)
    REGISTER_BUILDER(CalcPassTarget)
    REGISTER_BUILDER(CalcKickDirPF)
    REGISTER_BUILDER(StrikerDecide)
    REGISTER_BUILDER(CamTrackBall)
    REGISTER_BUILDER(CamFindBall)
    REGISTER_BUILDER(CamFastScan)
    REGISTER_BUILDER(CamScanField)
    REGISTER_BUILDER(newGoalieDecide)
    REGISTER_BUILDER(Y_Keeper)

    // REGISTER_BUILDER(SelfLocate)
    // REGISTER_BUILDER(SelfLocateEnterField)
    // REGISTER_BUILDER(SelfLocate1M)
    // REGISTER_BUILDER(SelfLocateBorder)
    // REGISTER_BUILDER(SelfLocate2T)
    // REGISTER_BUILDER(SelfLocateLT)
    // REGISTER_BUILDER(SelfLocatePT)
    // REGISTER_BUILDER(SelfLocate2X)
    REGISTER_BUILDER(SetVelocity)
    REGISTER_BUILDER(StepOnSpot)
    REGISTER_BUILDER(GoToFreekickPosition)
    REGISTER_BUILDER(GoToFreekickPositionDefender)
    REGISTER_BUILDER(GoToReadyPosition)
    REGISTER_BUILDER(GoToGoalBlockingPosition)
    REGISTER_BUILDER(TurnOnSpot)
    REGISTER_BUILDER(MoveToPoseOnField)
    REGISTER_BUILDER(GoBackInField)
    REGISTER_BUILDER(GoalieDecide)
    REGISTER_BUILDER(WaveHand)
    REGISTER_BUILDER(MoveHead)
    REGISTER_BUILDER(CheckAndStandUp)
    REGISTER_BUILDER(Assist)
    REGISTER_BUILDER(DefenderDecide)
    REGISTER_BUILDER(DefenceChase)
    REGISTER_BUILDER(DefenderPosition)

    // 注册 Locator 相关的节点
    brain->registerLocatorNodes(factory);

    // Action Nodes for debug
    REGISTER_BUILDER(CalibrateOdom)
    REGISTER_BUILDER(PrintMsg)
    REGISTER_BUILDER(PlaySound)
    REGISTER_BUILDER(Speak)
    

    string loadPath = resolveBehaviorTreeFilePath(brain->config->treeFilePath);
    factory.registerBehaviorTreeFromFile(loadPath);
    tree = factory.createTree("MainTree");
    if (loadPath != brain->config->treeFilePath) {
        std::error_code ec;
        std::filesystem::remove(loadPath, ec);
    }

    // 构造完成后，初始化 blackboard entry
    initEntry();
}

void BrainTree::initEntry()
{
    setEntry<string>("player_role", brain->config->playerRole);
    setEntry<int>("player_id", brain->config->playerId);
    setEntry<bool>("ball_location_known", false);
    setEntry<bool>("tm_ball_pos_reliable", false);
    setEntry<bool>("ball_out", false);
    setEntry<bool>("track_ball", true);
    setEntry<bool>("odom_calibrated", false);
    setEntry<string>("decision", "");
    setEntry<string>("defend_decision", "chase");
    setEntry<double>("ball_range", 0);
    setEntry<bool>("pass_active", false);
    setEntry<int>("pass_receiver_id", -1);
    setEntry<int>("pass_seq", 0);
    setEntry<double>("pass_target_x", 0.0);
    setEntry<double>("pass_target_y", 0.0);
    setEntry<double>("pass_target_theta", 0.0);
    setEntry<double>("pass_speed_limit", 0.8);
    setEntry<double>("kickyaw", 0.1);

    setEntry<int>("attacker_id", -1);
    setEntry<int>("shadow_id", -1);

    // 5v5 dynamic role assignment (computed each tick in StrikerDecide).
    setEntry<int>("lead_striker_id", -1);
    setEntry<int>("support_striker_id", -1);
    setEntry<int>("defender_close_id", -1);
    setEntry<int>("defender_far_id", -1);
    setEntry<int>("single_defender_id", -1);
    setEntry<string>("my_striker_role", "lead");
    setEntry<bool>("high_press_enabled", false);
    setEntry<bool>("high_press_opponent_possession", false);
    setEntry<double>("high_press_vx_limit", 0.0);
    setEntry<double>("nearest_opponent_ball_distance", -1.0);
    setEntry<double>("nearest_teammate_ball_distance", -1.0);
    setEntry<string>("vision_ball_possession_state", "UNKNOWN");

    setEntry<bool>("gamecontroller_isKickOff", true);
    setEntry<string>("gc_game_state", "");
    setEntry<string>("gc_game_sub_state_type", "NONE");
    setEntry<string>("gc_game_sub_state", "");
    setEntry<string>("gc_real_game_sub_state", "NONE");
    setEntry<bool>("is_kicking_off", false);
    setEntry<bool>("gc_is_kickoff_side", false);
    setEntry<bool>("gc_is_sub_state_kickoff_side", false);
    setEntry<bool>("gc_is_under_penalty", false);
    setEntry<bool>("is_defender", true);
    setEntry<bool>("is_ready", false); // yaman

    setEntry<bool>("need_check_behind", false);
    setEntry<bool>("pass_kick_active", false);
    setEntry<bool>("passkick_adjust_expired", false);
    setEntry<bool>("gc_set_play_prepare", false);
    setEntry<bool>("gc_set_play_execute", false);
    setEntry<bool>("gc_set_play_stopped", false);
    setEntry<bool>("gc_set_play_kick_done", false);
    setEntry<bool>("gc_set_play_early_kick_ready", false);
    setEntry<int>("gc_secondary_time", 0);
    setEntry<int>("gc_game_phase", 0);
    setEntry<bool>("gc_is_penalty_shootout", false);
    setEntry<bool>("gc_corner_kickoff_style", false);
    setEntry<bool>("gc_penalty_kickoff_style", false);

    setEntry<bool>("is_lead", true);
    setEntry<string>("goalie_mode", "attack"); 

    setEntry<int>("test_choice", 0);
    setEntry<int>("control_state", 1); // Explicit operator enable; no auto-motion on launch.
    setEntry<bool>("assist_chase", false);
    setEntry<bool>("assist_kick", false);
    setEntry<bool>("go_manual", false);

    setEntry<bool>("we_just_scored", false);
    setEntry<bool>("wait_for_opponent_kickoff", false);
    setEntry<bool>("is_defender", true);
    setEntry<bool>("whistle_detected_recently", false);


    // 自动视觉校准相关
    setEntry<string>("calibrate_state", "pitch");
    setEntry<double>("calibrate_pitch_center", 0.0);
    setEntry<double>("calibrate_pitch_step", 1.0);
    setEntry<double>("calibrate_yaw_center", 0.0);
    setEntry<double>("calibrate_yaw_step", 1.0);
    setEntry<double>("calibrate_z_center", 0.0);
    setEntry<double>("calibrate_z_step", 0.01);
}

void BrainTree::tick()
{
    tree.tickOnce();
}

NodeStatus SetVelocity::tick()
{
    double x, y, theta;
    vector<double> targetVec;
    getInput("x", x);
    getInput("y", y);
    getInput("theta", theta);

    auto res = brain->client->setVelocity(x, y, theta);
    return NodeStatus::SUCCESS;
}

NodeStatus StepOnSpot::tick()
{
    std::srand(std::time(0));
    double vx = (std::rand() / (RAND_MAX / 0.02)) - 0.01;

    auto res = brain->client->setVelocity(vx, 0, 0);
    return NodeStatus::SUCCESS;
}

NodeStatus KickLeg::tick()
{

    brain->client->kickLeg();
    return NodeStatus::SUCCESS;
}

NodeStatus PassKick::onStart()
{
    if (!brain->get_parameter("robot.enable_mechanical_kick").as_bool()) {
        RCLCPP_WARN_THROTTLE(brain->get_logger(), *brain->get_clock(), 3000, "PassKick disabled: private firmware API not verified");
        return NodeStatus::FAILURE;
    }
    _startTime = brain->get_clock()->now();
    _sent = false;
    _active = false;
    _stepFinished = false;

    getInput("settle_msec", _settleMSec);
    getInput("hold_msec", _holdMSec);
    getInput("step_msec", _stepMSec);
    getInput("step_vx", _stepVx);

    bool skipOpponentGoalLine = false;
    getInput("skip_opponent_goal_line", skipOpponentGoalLine);
    if (skipOpponentGoalLine && brain->isBallOnOpponentGoalLine()) {
        return NodeStatus::SUCCESS;
    }

    if (!ballReady() || !goalAligned()) {
        return NodeStatus::SUCCESS;
    }

    double cooldownMSec = 0.0;
    getInput("cooldown_msec", cooldownMSec);
    if (_hasSent && brain->msecsSince(_lastSentTime) < cooldownMSec) {
        return NodeStatus::SUCCESS;
    }

    _active = true;
    brain->tree->setEntry<bool>("pass_kick_active", true);
    brain->client->setVelocity(0, 0, 0, false, false, false);
    return NodeStatus::RUNNING;
}

NodeStatus PassKick::onRunning()
{
    if (!_active) {
        return NodeStatus::SUCCESS;
    }

    bool skipOpponentGoalLine = false;
    getInput("skip_opponent_goal_line", skipOpponentGoalLine);
    if ((skipOpponentGoalLine && brain->isBallOnOpponentGoalLine()) || !ballReady() || !goalAligned()) {
        clearActive();
        brain->client->setVelocity(0, 0, 0, false, false, false);
        return NodeStatus::SUCCESS;
    }

    if (!_stepFinished && _stepMSec > 0.0) {
        if (brain->msecsSince(_startTime) < _stepMSec) {
            brain->client->setVelocity(_stepVx, 0, 0, false, false, false);
            return NodeStatus::RUNNING;
        }

        _stepFinished = true;
        _startTime = brain->get_clock()->now();
        brain->client->setVelocity(0, 0, 0, false, false, false);
        return NodeStatus::RUNNING;
    }

    if (!_sent) {
        if (brain->msecsSince(_startTime) < _settleMSec) {
            brain->client->setVelocity(0, 0, 0, false, false, false);
            return NodeStatus::RUNNING;
        }

        int apiId = 100011;
        double kickSpeed = 4.5;
        getInput("api_id", apiId);
        getInput("kick_speed", kickSpeed);
        double kickDir = resolveKickDir();

        string body = format("{\"kick_speed\":%.3f,\"kick_dir\":%.3f}", kickSpeed, kickDir);
        int apiStatus = brain->client->callApi(static_cast<int64_t>(apiId), body);
        _sent = true;
        _hasSent = true;
        _lastSentTime = brain->get_clock()->now();
        _startTime = _lastSentTime;
        if (brain->tree->getEntry<bool>("gc_set_play_execute")
            || brain->tree->getEntry<bool>("gc_set_play_early_kick_ready")) {
            brain->tree->setEntry<bool>("gc_set_play_kick_done", true);
        }

        string debugMsg = format(
            "PassKick api: %d body: %s status: %d | range: %.3f x: %.3f y: %.3f yaw: %.3f",
            apiId, body.c_str(), apiStatus,
            brain->data->ball.range, brain->data->ball.posToRobot.x,
            brain->data->ball.posToRobot.y, brain->data->ball.yawToRobot);
        prtDebug(debugMsg);
        brain->log->logToScreen("tree/PassKick", debugMsg, 0x00FF00FF);
        return NodeStatus::RUNNING;
    }

    if (brain->msecsSince(_startTime) < _holdMSec) {
        brain->client->setVelocity(0, 0, 0, false, false, false);
        return NodeStatus::RUNNING;
    }

    clearActive();
    brain->client->setVelocity(0, 0, 0, false, false, false);
    return NodeStatus::SUCCESS;
}

void PassKick::onHalted()
{
    clearActive();
    brain->client->setVelocity(0, 0, 0, false, false, false);
}

double PassKick::resolveKickDir()
{
    bool autoKickDir = false;
    getInput("auto_kick_dir", autoKickDir);
    if (!autoKickDir) {
        double kickDir = 0.0;
        getInput("kick_dir", kickDir);
        return kickDir;
    }

    double targetBallY = 0.0;
    double kickDirRight = 9.0;
    double kickDirLeft = -9.0;
    getInput("target_ball_y", targetBallY);
    getInput("kick_dir_right", kickDirRight);
    getInput("kick_dir_left", kickDirLeft);
    return brain->data->ball.posToRobot.y < targetBallY ? kickDirRight : kickDirLeft;
}

bool PassKick::ballReady()
{
    if (!brain->data->ballDetected) return false;

    double maxBallRange, minBallX, maxBallX, targetBallY, maxAbsYError, maxAbsYaw;
    getInput("max_ball_range", maxBallRange);
    getInput("min_ball_x", minBallX);
    getInput("max_ball_x", maxBallX);
    getInput("target_ball_y", targetBallY);
    getInput("max_abs_y_error", maxAbsYError);
    getInput("max_abs_yaw", maxAbsYaw);

    auto ball = brain->data->ball;
    return ball.range <= maxBallRange
        && ball.posToRobot.x >= minBallX
        && ball.posToRobot.x <= maxBallX
        && fabs(ball.posToRobot.y - targetBallY) <= maxAbsYError
        && fabs(ball.yawToRobot) <= maxAbsYaw;
}

bool PassKick::goalAligned()
{
    bool requireGoalAlignment = false;
    getInput("require_goal_alignment", requireGoalAlignment);
    if (!requireGoalAlignment) return true;

    double maxKickDirError = 0.35;
    getInput("max_kick_dir_error", maxKickDirError);
    double error = fabs(toPInPI(brain->data->kickDir - brain->data->robotBallAngleToField));
    return error <= maxKickDirError;
}

void PassKick::clearActive()
{
    _active = false;
    brain->tree->setEntry<bool>("pass_kick_active", false);
}

NodeStatus CamTrackBall::tick()
{
    double pitch, yaw, ballX, ballY, deltaX, deltaY;
    const double pixToleranceX = brain->config->camPixX / 4.; 
    const double pixToleranceY = brain->config->camPixY / 4.;
    const double xCenter = brain->config->camPixX / 2;
    const double yCenter = brain->config->camPixY / 2; 

    auto log = [=](string msg) {
        brain->log->setTimeNow();
        brain->log->log("debug/CamTrackBall", rerun::TextLog(msg));
    };
    auto logTrackingBox = [=](int color, string label) {
        brain->log->setTimeNow();
        vector<rerun::Vec2D> mins;
        vector<rerun::Vec2D> sizes;
        mins.push_back(rerun::Vec2D{xCenter - pixToleranceX, yCenter - pixToleranceY});
        sizes.push_back(rerun::Vec2D{pixToleranceX * 2, pixToleranceY * 2});
        brain->log->log(
            "image/track_ball",
            rerun::Boxes2D::from_mins_and_sizes(mins, sizes)
                .with_labels({label})
                .with_colors(color)
        );   

    };

    bool iSeeBall = brain->data->ballDetected;
    bool iKnowBallPos = brain->tree->getEntry<bool>("ball_location_known");
    bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    if (!(iKnowBallPos || tmBallPosReliable))
        return NodeStatus::SUCCESS;

    if (!iSeeBall)
    { 
        if (iKnowBallPos) {
            pitch = brain->data->ball.pitchToRobot;
            yaw = brain->data->ball.yawToRobot;
        } else if (tmBallPosReliable) {
            pitch = brain->data->tmBall.pitchToRobot;
            yaw = brain->data->tmBall.yawToRobot;
        } else {
            log("reached impossible condition");
        }
        logTrackingBox(0x000000FF, "ball not detected"); 
    }
    else {      
        ballX = mean(brain->data->ball.boundingBox.xmax, brain->data->ball.boundingBox.xmin);
        ballY = mean(brain->data->ball.boundingBox.ymax, brain->data->ball.boundingBox.ymin);
        deltaX = ballX - xCenter;
        deltaY = ballY - yCenter; 
        
        if (std::fabs(deltaX) < pixToleranceX && std::fabs(deltaY) < pixToleranceY)
        {
            auto label = format("ballX: %.1f, ballY: %.1f, deltaX: %.1f, deltaY: %.1f", ballX, ballY, deltaX, deltaY);
            logTrackingBox(0x00FF00FF, label);
            return NodeStatus::SUCCESS;
        }

        double smoother = 1.5;
        double deltaYaw = deltaX / brain->config->camPixX * brain->config->camAngleX / smoother;
        double deltaPitch = deltaY / brain->config->camPixY * brain->config->camAngleY / smoother;

        pitch = brain->data->headPitch + deltaPitch;
        yaw = brain->data->headYaw - deltaYaw;
        auto label = format("ballX: %.1f, ballY: %.1f, deltaX: %.1f, deltaY: %.1f, pitch: %.1f, yaw: %.1f", ballX, ballY, deltaX, deltaY, pitch, yaw);
        logTrackingBox(0xFF0000FF, label);
    }

    brain->client->moveHead(pitch, yaw);
    return NodeStatus::SUCCESS;
}

CamFindBall::CamFindBall(const string &name, const NodeConfig &config, Brain *_brain) : SyncActionNode(name, config), brain(_brain)
{
    double lowPitch = 1.0;
    double highPitch = 0.45;
    double leftYaw = 1.1;
    double rightYaw = -1.1;

    _cmdSequence[0][0] = lowPitch;
    _cmdSequence[0][1] = leftYaw;
    _cmdSequence[1][0] = lowPitch;
    _cmdSequence[1][1] = 0;
    _cmdSequence[2][0] = lowPitch;
    _cmdSequence[2][1] = rightYaw;
    _cmdSequence[3][0] = highPitch;
    _cmdSequence[3][1] = rightYaw;
    _cmdSequence[4][0] = highPitch;
    _cmdSequence[4][1] = 0;
    _cmdSequence[5][0] = highPitch;
    _cmdSequence[5][1] = leftYaw;

    _cmdIndex = 0;
    _cmdIntervalMSec = 800;
    _cmdRestartIntervalMSec = 50000;
    _timeLastCmd = brain->get_clock()->now();
}

NodeStatus CamFindBall::tick()
{
    if (brain->data->ballDetected)
    {
        return NodeStatus::SUCCESS;
    }

    auto curTime = brain->get_clock()->now();
    auto timeSinceLastCmd = (curTime - _timeLastCmd).nanoseconds() / 1e6;
    if (timeSinceLastCmd < _cmdIntervalMSec)
    {
        return NodeStatus::SUCCESS;
    } 
    else if (timeSinceLastCmd > _cmdRestartIntervalMSec)
    {                 
        _cmdIndex = 0; 
    }
    else
    { 
        _cmdIndex = (_cmdIndex + 1) % (sizeof(_cmdSequence) / sizeof(_cmdSequence[0]));
    }

    brain->client->moveHead(_cmdSequence[_cmdIndex][0], _cmdSequence[_cmdIndex][1]);
    _timeLastCmd = brain->get_clock()->now();
    return NodeStatus::SUCCESS;
}

NodeStatus CamScanField::tick()
{
    auto sec = brain->get_clock()->now().seconds();
    auto msec = static_cast<unsigned long long>(sec * 1000);
    double lowPitch, highPitch, leftYaw, rightYaw;
    getInput("low_pitch", lowPitch);
    getInput("high_pitch", highPitch);
    getInput("left_yaw", leftYaw);
    getInput("right_yaw", rightYaw);
    int msecCycle;
    getInput("msec_cycle", msecCycle);

    int cycleTime = msec % msecCycle;
    double pitch = cycleTime > (msecCycle / 2.0) ? lowPitch : highPitch;
    double yaw = cycleTime < (msecCycle / 2.0) ? (leftYaw - rightYaw) * (2.0 * cycleTime / msecCycle) + rightYaw : (leftYaw - rightYaw) * (2.0 * (msecCycle - cycleTime) / msecCycle) + rightYaw;

    brain->client->moveHead(pitch, yaw);
    return NodeStatus::SUCCESS;
}

NodeStatus Chase::tick()
{
    auto log = [=](string msg) {
        brain->log->setTimeNow();
        brain->log->log("debug/Chase4", rerun::TextLog(msg));
    };
    log("ticked");
    
    double vxLimit, vyLimit, vthetaLimit, dist, safeDist, v;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    getInput("vtheta_limit", vthetaLimit);
    getInput("dist", dist);
    getInput("safe_dist", safeDist);
    getInput("speed", v);
    bool kickDirOverride;
    double overrideKickDir;
    getInput("kick_dir_override", kickDirOverride);
    getInput("kick_dir", overrideKickDir);
    bool avoidObstacle;
    brain->get_parameter("obstacle_avoidance.avoid_during_chase", avoidObstacle);
    double oaSafeDist;
    brain->get_parameter("obstacle_avoidance.chase_ao_safe_dist", oaSafeDist);
    const bool highPressEligible = isHighPressEligible(brain);
    const bool highPressPossession = brain->tree->getEntry<bool>("high_press_opponent_possession");
    const double normalVxLimit = vxLimit;
    vxLimit = updateHighPressFilteredVxLimit(brain, vxLimit);
    if (highPressEligible) {
        log(format(
            "high_press_control possession=%d normalVx=%.2f aggressiveVx=%.2f filteredVx=%.2f",
            highPressPossession ? 1 : 0,
            normalVxLimit,
            brain->tree->getEntry<double>("high_press_vx_limit"),
            vxLimit));
    }

    if (
        brain->config->limitNearBallSpeed
        && brain->data->ball.range < brain->config->nearBallRange
    ) {
        vxLimit = min(brain->config->nearBallSpeedLimit, vxLimit);
    }

    double ballRange = brain->data->ball.range;
    double ballYaw = brain->data->ball.yawToRobot;
    double kickDir = kickDirOverride ? overrideKickDir : brain->data->kickDir;
    double theta_br = atan2(
        brain->data->robotPoseToField.y - brain->data->ball.posToField.y,
        brain->data->robotPoseToField.x - brain->data->ball.posToField.x
    );
    double theta_rb = brain->data->robotBallAngleToField;
    auto ballPos = brain->data->ball.posToField;


    double vx, vy, vtheta;
    Pose2D target_f, target_r; 
    static string targetType = "direct"; 
    static double circleBackDir = 1.0; 
    double dirThreshold = M_PI / 2;
    if (targetType == "direct") dirThreshold *= 1.2;


    // 计算目标点
    if (fabs(toPInPI(kickDir - theta_rb)) < dirThreshold) {
        log("targetType = direct");
        targetType = "direct";
        target_f.x = ballPos.x - dist * cos(kickDir);
        target_f.y = ballPos.y - dist * sin(kickDir);
    } else {
        targetType = "circle_back";
        double cbDirThreshold = 0.0; 
        cbDirThreshold -= 0.2 * circleBackDir; 
        circleBackDir = toPInPI(theta_br - kickDir) > cbDirThreshold ? 1.0 : -1.0;
        log(format("targetType = circle_back, circleBackDir = %.1f", circleBackDir));
        double tanTheta = theta_br + circleBackDir * acos(min(1.0, safeDist/max(ballRange, 1e-5))); 
        target_f.x = ballPos.x + safeDist * cos(tanTheta);
        target_f.y = ballPos.y + safeDist * sin(tanTheta);
    }
    target_r = brain->data->field2robot(target_f);
    brain->log->setTimeNow();
    brain->log->logBall("field/chase_target", Point({target_f.x, target_f.y, 0}), 0xFFFFFFFF, false, false);
            
    double targetDir = atan2(target_r.y, target_r.x);
    double distToObstacle = brain->distToObstacle(targetDir);
    if (avoidObstacle && distToObstacle < oaSafeDist) {
        log("avoid obstacle");
        auto avoidDir = brain->calcAvoidDir(targetDir, oaSafeDist);
        const double speed = 0.5;
        vx = speed * cos(avoidDir);
        vy = speed * sin(avoidDir);
        vtheta = ballYaw;
    } else {
        vx = min(vxLimit, v*brain->data->ball.range);
        vy = 0;
        vtheta = targetDir;
        if (fabs(targetDir) < 0.1 && ballRange > 2.0) vtheta = 0.0;
        vx *= sigmoid((fabs(vtheta)), 1, 3); 
    }

    vx = cap(vx, vxLimit, -vxLimit);
    vy = cap(vy, vyLimit, -vyLimit);
    vtheta = cap(vtheta, vthetaLimit, -vthetaLimit);

    static double smoothVx = 0.0;
    static double smoothVy = 0.0;
    static double smoothVtheta = 0.0;
    smoothVx = smoothVx * 0 + vx * 1;
    smoothVy = smoothVy * 0.7 + vy * 0.3;
    smoothVtheta = smoothVtheta * 0.7 + vtheta * 0.3;

    // brain->client->setVelocity(smoothVx, smoothVy, smoothVtheta, false, false, false);
    brain->client->setVelocity(vx, vy, vtheta, false, false, false);
    return NodeStatus::SUCCESS;
}

NodeStatus SimpleChase::tick()
{
    double stopDist, stopAngle, vyLimit, vxLimit;
    getInput("stop_dist", stopDist);
    getInput("stop_angle", stopAngle);
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    vxLimit = updateHighPressFilteredVxLimit(brain, vxLimit);

    if (!brain->tree->getEntry<bool>("ball_location_known"))
    {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    double vx = brain->data->ball.posToRobot.x;
    double vy = brain->data->ball.posToRobot.y;
    double vtheta = brain->data->ball.yawToRobot * 4.0; 

    double linearFactor = 1 / (1 + exp(3 * (brain->data->ball.range * fabs(brain->data->ball.yawToRobot)) - 3)); 
    vx *= linearFactor;
    vy *= linearFactor;

    vx = cap(vx, vxLimit, -1.0);    
    vy = cap(vy, vyLimit, -vyLimit); 

    if (brain->data->ball.range < stopDist)
    {
        vx = 0;
        vy = 0;
        // if (fabs(brain->data->ball.yawToRobot) < stopAngle) vtheta = 0; 
    }

    brain->client->setVelocity(vx, vy, vtheta, false, false, false);
    return NodeStatus::SUCCESS;
}

// NodeStatus SimpleChase::tick()
// {
//     double stopDist, stopAngle, vyLimit, vxLimit;
//     getInput("stop_dist", stopDist);
//     getInput("stop_angle", stopAngle);
//     getInput("vx_limit", vxLimit);
//     getInput("vy_limit", vyLimit);

//     if (!brain->tree->getEntry<bool>("ball_location_known"))
//     {
//         // Be explicit about stopping the robot when we lose the ball,
//         // so no residual velocity from previous nodes keeps running.
//         brain->client->setVelocity(0, 0, 0);
//         return NodeStatus::SUCCESS;
//     }

//     double vx = brain->data->ball.posToRobot.x;
//     double vy = brain->data->ball.posToRobot.y;
//     double vtheta = brain->data->ball.yawToRobot * 4.0; 

//     double linearFactor = 1 / (1 + exp(3 * (brain->data->ball.range * fabs(brain->data->ball.yawToRobot)) - 3)); 
//     vx *= linearFactor;
//     vy *= linearFactor;

//     // Use symmetric limits for vx, like in other motion nodes.
//     vx = cap(vx, vxLimit, -vxLimit);
//     vy = cap(vy, vyLimit, -vyLimit); 

//     if (brain->data->ball.range < stopDist)
//     {
//         vx = 0;
//         vy = 0;
//         // When we're within the stop distance and roughly aligned, also stop rotating,
//         // matching the behaviour of Adjust/other nodes that zero vtheta near the target.
//         if (fabs(brain->data->ball.yawToRobot) < stopAngle) vtheta = 0; 
//     }

//     brain->client->setVelocity(vx, vy, vtheta, false, false, false);
//     return NodeStatus::SUCCESS;
// }


// NodeStatus GoToFreekickPosition::onStart() {
//     // brain->log->log("debug/freekick_position/onStart", rerun::TextLog(format("stage onStart")));
//     _isInFinalAdjust = false;
//     return NodeStatus::RUNNING;
// }

// NodeStatus GoToFreekickPosition::onRunning() {
//     auto log = [=](string msg) {
//         // brain->log->setTimeNow();
//         // brain->log->log("debug/GoToFreekickPosition", rerun::TextLog(msg));
//     };
//     log("running");


//     string side;
//     getInput("side", side);
//     if (side !="attack" && side != "defense") return NodeStatus::SUCCESS;
    
//     Pose2D targetPose;
//     auto fd = brain->config->fieldDimensions;
//     auto ballPos = brain->data->ball.posToField;
//     auto robotPose = brain->data->robotPoseToField;

//     if (side == "attack") {
//         double targetDir = brain->data->kickDir;
//        double dist;
//        getInput("attack_dist", dist);

//        targetPose.x = ballPos.x - dist * cos(targetDir);
//        targetPose.y = ballPos.y - dist * sin(targetDir);
//        targetPose.theta = targetDir;

//         if (brain->config->numOfPlayers == 3 && brain->data->liveCount >= 2)
//         {
//             if (!brain->isPrimaryStriker()) {
//                 targetPose.y = 0;
//                 targetPose.x -= 1.5;
//                 if (targetPose.x < -fd.length / 2.0 + fd.goalAreaLength) targetPose.x = -fd.length / 2.0 + fd.goalAreaLength;
//                 auto buffer = 2.0;
//                 auto targetXPose = brain->config->fieldDimensions.length / 2 - buffer;
//                 if (targetPose.x > targetXPose) {
//                     targetPose.x = targetXPose;
//                     targetPose.theta = 0;
//                 }
//             }
//         }

//     } else if (side == "defense") {
//         double targetDir = atan2(ballPos.y, ballPos.x + fd.length / 2);
//         double dist;
//         getInput("defense_dist", dist);
//         targetPose.x = ballPos.x - dist * cos(targetDir);
//         targetPose.y = ballPos.y - dist * sin(targetDir);
//         targetPose.theta = targetDir;
//         if (ballPos.x < -fd.length / 2 + 1.0)  targetPose.x = -fd.length / 2 + 1.5;

//         if (brain->config->numOfPlayers == 3 && brain->data->liveCount >= 2)
//         {
//             if (!brain->isPrimaryStriker()) {
//                 targetPose.y = targetPose.y > 0 ? targetPose.y - 1.0 : targetPose.y + 1.0;
//             }
//         }
//     }

//     double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
//     double deltaDir = toPInPI(targetPose.theta - robotPose.theta);


//     if ( 
//         dist < 0.2 
//         && fabs(deltaDir) < 0.1
//     ) {
//         brain->client->setVelocity(0, 0, 0);
//         return NodeStatus::SUCCESS;
//     }

//     if (!brain->get_parameter("obstacle_avoidance.enable_freekick_avoid").as_bool() || dist < 1.0 || _isInFinalAdjust) {
//         _isInFinalAdjust = true; 
//         auto targetPose_r = brain->data->field2robot(targetPose);

//         double vx = targetPose_r.x;
//         double vy = targetPose_r.y;
//         double vtheta = brain->data->ball.yawToRobot * 4.0; 

//         double linearFactor = 1 / (1 + exp(3 * (brain->data->ball.range * fabs(brain->data->ball.yawToRobot)) - 3)); 
//         vx *= linearFactor;
//         vy *= linearFactor;


//         Line path = {robotPose.x, robotPose.y, targetPose.x, targetPose.y};
//         if (
//             pointMinDistToLine(Point2D({ballPos.x, ballPos.y}), path) < 0.5
//             && brain->data->ball.range < 1.0
//         ) {
//             vx = min(0.0, vx);
//             vy = vy >= 0 ? vy + 0.1: vy - 0.1;
//         }

//         double vxLimit, vyLimit;
//         getInput("vx_limit", vxLimit);
//         getInput("vy_limit", vyLimit);
//         vx = cap(vx, vxLimit, -1.0);    
//         vy = cap(vy, vyLimit, -vyLimit);    
        

//         brain->client->setVelocity(vx, vy, vtheta, false, false, false);
//         return NodeStatus::RUNNING;
//     }

//     double longRangeThreshold = 1.0;
//     double turnThreshold = 0.4;
//     double vxLimit = 0.6;
//     double vyLimit = 0.5;
//     double vthetaLimit = 1.5;
//     bool avoidObstacle = true;
//     // brain->log->log("debug/freekick_position", rerun::TextLog(format("stage move: targetPose: (%.2f, %.2f, %.2f)", targetPose.x, targetPose.y, targetPose.theta)));
//     brain->client->moveToPoseOnField3(targetPose.x, targetPose.y, targetPose.theta, longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, 0.2, 0.2, 0.1, avoidObstacle);

//     return NodeStatus::RUNNING;
// }

// void GoToFreekickPosition::onHalted() {
//     // brain->log->log("debug/freekick_position/onHault", rerun::TextLog(format("stage OnHalted")));
// }

NodeStatus GoToFreekickPosition::onStart() {
    // brain->log->log("debug/freekick_position/onStart", rerun::TextLog(format("stage onStart")));
    _isInFinalAdjust = false;
    _wentToOrigin = false;
    return NodeStatus::RUNNING;
}

NodeStatus GoToFreekickPosition::onRunning() {
    auto log = [=](std::string msg) {
        // brain->log->setTimeNow();
        // brain->log->log("debug/GoToFreekickPosition", rerun::TextLog(msg));
    };
    log("running");
    brain->reportSetPlayTarget(999, false);

    std::string side;
    getInput("side", side);
    if (side != "attack" && side != "defense") return NodeStatus::SUCCESS;

    Pose2D targetPose;
    auto fd = brain->config->fieldDimensions;
    auto ballPos = brain->data->ball.posToField;
    auto robotPose = brain->data->robotPoseToField;

    // =========================
    // PRE-PHASE: go to (0,0,0) if requested
    // =========================
    bool startAtOrigin = false;
    (void)getInput("start_at_origin", startAtOrigin); // default false if not provided

    if (startAtOrigin && !_wentToOrigin) {
        Pose2D originPose{0.0, 0.0, 0.0};

        double dist0 = norm(originPose.x - robotPose.x, originPose.y - robotPose.y);
        double deltaDir0 = toPInPI(originPose.theta - robotPose.theta);

        if (dist0 < 0.2 && fabs(deltaDir0) < 0.1) {
            _wentToOrigin = true; // reached origin, continue to normal freekick logic
            brain->client->setVelocity(0, 0, 0, false, false, false);
        } else {
            // near/far split reusing your existing thresholds & planner
            if (!brain->get_parameter("obstacle_avoidance.enable_freekick_avoid").as_bool() || dist0 < 1.0 || _isInFinalAdjust) {
                _isInFinalAdjust = true;
                auto origin_r = brain->data->field2robot(originPose);

                double vx = origin_r.x;
                double vy = origin_r.y;
                // simple heading settle toward 0 (face field +X), modest gain
                double vtheta = toPInPI(-brain->data->robotPoseToField.theta) * 2.0;

                double vxLimit = 0.6, vyLimit = 0.5;
                (void)getInput("vx_limit", vxLimit);
                (void)getInput("vy_limit", vyLimit);
                vx = cap(vx, vxLimit, -1.0);
                vy = cap(vy, vyLimit, -vyLimit);

                brain->client->setVelocity(vx, vy, vtheta, false, false, false);
            } else {
                double longRangeThreshold = 1.0;
                double turnThreshold = 0.4;
                double vxLimit = 0.6;
                double vyLimit = 0.5;
                double vthetaLimit = 1.5;
                bool avoidObstacle = true;
                brain->client->moveToPoseOnField3(
                    originPose.x, originPose.y, originPose.theta,
                    longRangeThreshold, turnThreshold,
                    vxLimit, vyLimit, vthetaLimit,
                    0.2, 0.2, 0.1, avoidObstacle
                );
            }
            return NodeStatus::RUNNING; // keep moving to origin
        }
    }

    // =========================
    // NORMAL FREEKICK POSITIONING (unchanged)
    // =========================
    if (side == "attack") {
        const bool ourGoalKickStrikerSpread = (
            brain->data->realGameSubState == "GOAL_KICK"
            && brain->tree->getEntry<std::string>("player_role") != "goal_keeper"
        );

        if (ourGoalKickStrikerSpread) {
            // Our goal kick: only the keeper approaches the ball. Slots 2/3 keep
            // the tested close-wide/far-central outlets; in 5v5 slots 4/5 hold
            // opposite front corners of our penalty area.
            const int slotId = brain->config->effectiveSlotId();
            const bool fivePlayerDefenderCorner =
                brain->config->numOfPlayers >= 4 && (slotId == 4 || slotId == 5);
            const double goalX = -fd.length / 2.0;
            const double penaltyFrontX = goalX + fd.penaltyAreaLength + 0.5;
            const double lengthScale = fd.length / 14.0;
            const double avoidanceRadius = fd.circleRadius + 0.50;
            const double fieldMargin = 0.3;
            const double maxY = fd.width / 2.0 - fieldMargin;
            const double minY = -maxY;
            const double lateralSep = std::min(1.3, std::max(0.85, fd.width * 0.11));
            const double ballSideSign = (ballPos.y >= 0.0) ? 1.0 : -1.0;

            const double closeX = std::max(
                penaltyFrontX + 0.45 * lengthScale,
                ballPos.x + 0.85 * lengthScale
            );
            const double farX = std::max(
                penaltyFrontX + 2.2 * lengthScale,
                goalX + fd.length * 0.30
            );

            if (slotId == 2) {
                targetPose.x = closeX;
                targetPose.y = cap(ballPos.y + ballSideSign * lateralSep, maxY, minY);
            } else if (slotId == 3) {
                targetPose.x = std::max(farX, ballPos.x + 2.0 * lengthScale);
                targetPose.y = cap(ballPos.y * 0.35, maxY, minY);
            } else if (slotId == 4 && brain->config->numOfPlayers >= 4) {
                // 5v5 defender 1: left front corner of our penalty area.
                targetPose.x = penaltyFrontX;
                targetPose.y = fd.penaltyAreaWidth / 2.0;
            } else if (slotId == 5 && brain->config->numOfPlayers >= 4) {
                // 5v5 defender 2: right front corner of our penalty area.
                targetPose.x = penaltyFrontX;
                targetPose.y = -fd.penaltyAreaWidth / 2.0;
            } else if (slotId == 4) {
                // Legacy numOfPlayers < 4 fallback for substitute/tactical slot 4;
                // the >= 4 case was handled above, so this preserves the 3v3 path.
                targetPose.x = farX;
                targetPose.y = cap(
                    ballPos.y + (ballPos.y >= 0.0 ? lateralSep * 1.6 : -lateralSep * 0.6),
                    maxY, minY
                );
            } else if (slotId == 5) {
                // Legacy numOfPlayers < 4 fallback for substitute/tactical slot 5;
                // the >= 4 case was handled above, so this preserves the 3v3 path.
                targetPose.x = std::max(farX, ballPos.x + 2.5 * lengthScale);
                targetPose.y = cap(ballPos.y * 0.15, maxY * 0.5, minY * 0.5);
            } else {
                targetPose.x = farX;
                targetPose.y = cap(ballPos.y * 0.35, maxY, minY);
            }

            const double minTargetX = fivePlayerDefenderCorner ? penaltyFrontX : penaltyFrontX + 0.25;
            targetPose.x = cap(targetPose.x, fd.length / 2.0 - fieldMargin, minTargetX);
            targetPose.y = cap(targetPose.y, maxY, minY);

            double dx = targetPose.x - ballPos.x;
            double dy = targetPose.y - ballPos.y;
            double dBall = norm(dx, dy);
            if (dBall < avoidanceRadius) {
                if (dBall > 1e-6) {
                    targetPose.x = ballPos.x + avoidanceRadius * dx / dBall;
                    targetPose.y = ballPos.y + avoidanceRadius * dy / dBall;
                } else {
                    targetPose.x = ballPos.x + avoidanceRadius;
                    targetPose.y = ballPos.y;
                }
                targetPose.x = std::max(targetPose.x, minTargetX);
                targetPose.y = cap(targetPose.y, maxY, minY);
            }

            targetPose.theta = atan2(ballPos.y - targetPose.y, ballPos.x - targetPose.x);
        } else {
        // For GK goal kick: stand behind ball angled toward field center.
        // kickDir was already set by computeSetPieceKickDir to atan2(-ball.y*0.3, 1.0).
        // Re-derive it here so position and kick direction stay in sync.
        const bool isGKGoalKick = (
            brain->data->realGameSubState == "GOAL_KICK"
            && brain->tree->getEntry<std::string>("player_role") == "goal_keeper"
        );
        double targetDir = isGKGoalKick
            ? atan2(-ballPos.y * 0.3, 1.0)
            : brain->data->kickDir;
        // GK goal kick: use a short stand-off (0.3 m) so the target stays inside
        // the field.  Normal freekick uses the configured attack_dist (default 0.7 m).
        double dist = isGKGoalKick ? 0.3 : [&]{ double d; getInput("attack_dist", d); return d; }();

        targetPose.x = ballPos.x - dist * cos(targetDir);
        targetPose.y = ballPos.y - dist * sin(targetDir);
        // For GK goal kick, clamp position to stay inside the field.
        if (isGKGoalKick)
            targetPose.x = std::max(targetPose.x, -fd.length / 2.0 + 0.15);
        targetPose.theta = targetDir;

        // If the ball is on/near a boundary line, place robot OUTSIDE the field first,
        // so it kicks the ball inward (kick-in style) instead of from inside the field.
        const double eps = 0.15;                 // boundary proximity threshold (m)
        const double out_off = 0.25;            // how far to stand outside (m)
        const double axis_back = std::min(0.20, std::max(0.0, dist)); // small backoff along -kick axis
        const double sx = fd.length / 2.0;
        const double sy = fd.width / 2.0;

        bool near_left_goal  = std::fabs(ballPos.x + sx) < eps;
        bool near_right_goal = std::fabs(ballPos.x - sx) < eps;
        bool near_bottom_side = std::fabs(ballPos.y + sy) < eps;
        bool near_top_side    = std::fabs(ballPos.y - sy) < eps;

        bool outsideApplied = false;
        if (near_top_side || near_bottom_side) {
            // Sideline: stand outside along ±Y, then back off along -kick axis, clamp to remain outside
            double signy = (ballPos.y >= 0.0) ? 1.0 : -1.0;
            double y_out = signy * (sy + out_off);
            targetPose.x = ballPos.x - axis_back * std::cos(targetDir);
            targetPose.y = y_out       - axis_back * std::sin(targetDir);
            if (signy * targetPose.y < sy + out_off) targetPose.y = y_out; // ensure outside
            targetPose.theta = targetDir;
            outsideApplied = true;
        } else if (near_left_goal || near_right_goal) {
            // Goal line: stand outside along ±X, then back off along -kick axis, clamp to remain outside
            double signx = (ballPos.x >= 0.0) ? 1.0 : -1.0;
            double x_out = signx * (sx + out_off);
            targetPose.x = x_out       - axis_back * std::cos(targetDir);
            targetPose.y = ballPos.y   - axis_back * std::sin(targetDir);
            if (signx * targetPose.x < sx + out_off) targetPose.x = x_out; // ensure outside
            targetPose.theta = targetDir;
            outsideApplied = true;
        }

        targetPose.theta = targetDir;  // use locally-computed dir (GK goal-kick safe, not stale cache)

        const bool isGK = (brain->tree->getEntry<std::string>("player_role") == "goal_keeper");
        if (!outsideApplied && !isGK && brain->config->numOfPlayers == 3 && brain->data->liveCount >= 2) {
            if (!brain->isPrimaryStriker()) {
                // Scale adult-tuned offsets (1.5m back, 2.0m buffer) to field length.
                const double lengthScale = fd.length / 14.0;
                targetPose.y = 0;
                targetPose.x -= 1.5 * lengthScale;
                if (targetPose.x < -fd.length / 2.0 + fd.goalAreaLength)
                    targetPose.x = -fd.length / 2.0 + fd.goalAreaLength;
                auto buffer = 2.0 * lengthScale;
                auto targetXPose = brain->config->fieldDimensions.length / 2 - buffer;
                if (targetPose.x > targetXPose) {
                    targetPose.x = targetXPose;
                    targetPose.theta = 0;
                }
            }
        }

        const std::string realState = brain->data->realGameSubState;
        const bool scopedFivePlayerRestart =
            brain->config->numOfPlayers >= 4
            && (
                realState == "DIRECT_FREEKICK"
                || realState == "INDIRECT_FREEKICK"
                || realState == "CORNER_KICK"
                || realState == "THROW_IN"
                || realState == "PENALTY_KICK"
            );

        if (scopedFivePlayerRestart && !isGK) {
            const int slotId = brain->config->effectiveSlotId();

            if (slotId == 3) {
                // Preserve the tested 3v3 back-centre support calculation.
                // In 5v5 this also separates support from the boundary kicker
                // during corners and throw-ins.
                const double lengthScale = fd.length / 14.0;
                targetPose.y = 0;
                targetPose.x -= 1.5 * lengthScale;
                if (targetPose.x < -fd.length / 2.0 + fd.goalAreaLength)
                    targetPose.x = -fd.length / 2.0 + fd.goalAreaLength;
                auto buffer = 2.0 * lengthScale;
                auto targetXPose = brain->config->fieldDimensions.length / 2 - buffer;
                if (targetPose.x > targetXPose) {
                    targetPose.x = targetXPose;
                    targetPose.theta = 0;
                }
            }
            else if (slotId == 4 || slotId == 5) {
                // Copied from DefenderPosition::tick(); keep this block in sync
                // if the normal open-play defender formula is ever changed.
                const double mirrorFraction = 0.33;
                const double oppQuarterFraction = 0.25;
                const double goalX = -fd.length / 2.0;
                const double goalieFrontX = goalX + fd.goalAreaLength;
                const double thirdGoal = fd.goalWidth / 3.0;
                const double maxY = fd.width / 2.0 - 0.3;
                const double closeOffset = 2.5;
                const double farOffset = 1.5;
                const double closeHoldX = goalieFrontX + closeOffset;
                const double farHoldX = goalieFrontX + farOffset;
                const bool isClose = (slotId == 4);
                const bool ballOnOppHalf = (ballPos.x >= 0.0);
                const bool ballDeepInOpp =
                    ballOnOppHalf && (ballPos.x > fd.length * oppQuarterFraction);

                double targetX = 0.0;
                double targetY = 0.0;

                if (ballDeepInOpp && isClose) {
                    targetX = 0.0;
                    targetY = ballPos.y * mirrorFraction;
                } else {
                    double imaginaryGoalY;
                    if (ballOnOppHalf) {
                        if (ballDeepInOpp) {
                            double side = (ballPos.y >= 0.0) ? +1.0 : -1.0;
                            imaginaryGoalY = side * thirdGoal;
                        } else {
                            imaginaryGoalY = isClose ? +thirdGoal : -thirdGoal;
                        }
                    } else {
                        const bool ballInCenterStrip =
                            std::fabs(ballPos.y) <= fd.circleRadius;
                        if (ballInCenterStrip) {
                            imaginaryGoalY = isClose ? +thirdGoal : -thirdGoal;
                        } else {
                            double side = (ballPos.y > 0.0) ? +1.0 : -1.0;
                            imaginaryGoalY =
                                isClose ? side * (2.0 * thirdGoal) : side * thirdGoal;
                        }
                    }

                    targetX = isClose ? closeHoldX : farHoldX;
                    targetY =
                        imaginaryGoalY + (ballPos.y - imaginaryGoalY) * mirrorFraction;
                }

                targetPose.x = targetX;
                targetPose.y = std::clamp(targetY, -maxY, maxY);
                targetPose.theta = brain->data->robotBallAngleToField;
            }
        }

        } // end !ourGoalKickStrikerSpread

    } else if (side == "defense") {
        const bool opponentGoalKick =
            brain->data->realGameSubState == "GOAL_KICK";
        double opponentGoalKickPenaltyMargin;
        getInput("opponent_goal_kick_penalty_margin", opponentGoalKickPenaltyMargin);
        opponentGoalKickPenaltyMargin = std::max(0.0, opponentGoalKickPenaltyMargin);

        // 5v5 defensive freekick.
        //
        // Replaces the teammate "defending freekick" diff, which split slots by
        // static config role (myRole == "defender" + rank within aliveDefenders).
        // That doesn't work for us because no robot is configured as "defender" —
        // every field robot is "striker" and the defender sub-role is decided
        // each tick by cost in StrikerDecide. So we read `my_striker_role` from
        // the blackboard instead of `player_role` from config.
        //
        // Also: the teammate Defender 3 was placed at fd.width/2 + 0.35 (outside
        // the touchline). The defender_far slot below stays clamped inside the
        // field via cap(targetPose.y, maxY, -maxY).
        //
        // Lead presses, support takes a lateral slot, defender_close sits
        // between ball and our goal, defender_far flanks ball-side. All robots
        // stay >= avoidanceRadius (center-circle radius per Rule §13.3.2) away
        // from the ball; the helpers below enforce this for BOTH the 5v5 and
        // 3v3 paths so neither violates the freekick avoidance rule.
        const std::string myStrikerRole = brain->tree->getEntry<std::string>("my_striker_role");

        double targetDir = atan2(ballPos.y, ballPos.x + fd.length / 2);
        double dist;
        getInput("defense_dist", dist);
        // Rule §13.3.2: defenders must stay outside the center-circle radius
        // from the ball during any free kick. 50 cm safety margin.
        const double avoidanceRadius = fd.circleRadius + 0.50;
        dist = std::max(dist, avoidanceRadius);

        // Default: old "in front of ball facing our goal" slot (used by lead).
        targetPose.x = ballPos.x - dist * cos(targetDir);
        targetPose.y = ballPos.y - dist * sin(targetDir);
        targetPose.theta = targetDir;
        // Adult-tuned 1.0m / 1.5m offsets from own goal scaled to field length.
        const double freekickDefLengthScale = fd.length / 14.0;
        if (ballPos.x < -fd.length / 2 + 1.0 * freekickDefLengthScale)
            targetPose.x = -fd.length / 2 + 1.5 * freekickDefLengthScale;

        const double fieldMargin = 0.3;
        const double fieldMaxX = fd.length / 2.0 - fieldMargin;
        const double fieldMinX = -fd.length / 2.0 + fieldMargin;
        const double fieldMaxY = fd.width / 2.0 - fieldMargin;
        const double fieldMinY = -fd.width / 2.0 + fieldMargin;

        // If the computed targetPose is inside the avoidance radius, push it
        // out to the ring boundary along role-priority directions.
        auto enforceOutsideAvoidanceRegion = [&]() {
            double dx = targetPose.x - ballPos.x;
            double dy = targetPose.y - ballPos.y;
            double d = norm(dx, dy);
            if (d >= avoidanceRadius) return;

            auto tryDirection = [&](double ux, double uy) -> bool {
                double len = norm(ux, uy);
                if (len < 1e-6) return false;

                Pose2D candidate = targetPose;
                candidate.x = ballPos.x + avoidanceRadius * ux / len;
                candidate.y = ballPos.y + avoidanceRadius * uy / len;

                candidate.x = cap(candidate.x, fieldMaxX, fieldMinX);
                candidate.y = cap(candidate.y, fieldMaxY, fieldMinY);

                if (norm(candidate.x - ballPos.x, candidate.y - ballPos.y) < avoidanceRadius - 1e-6) {
                    return false;
                }

                targetPose.x = candidate.x;
                targetPose.y = candidate.y;
                targetPose.theta = atan2(ballPos.y - targetPose.y, ballPos.x - targetPose.x);
                return true;
            };

            const double toCenterY = (ballPos.y >= 0.0) ? -1.0 : 1.0;
            const double toTouchlineY = -toCenterY;

            bool fixed = false;
            if (myStrikerRole == "lead") {
                fixed =
                    tryDirection(-cos(targetDir), -sin(targetDir)) ||
                    tryDirection(-1.0, 0.0) ||
                    tryDirection(0.0, toCenterY);
            }
            else if (myStrikerRole == "support") {
                fixed =
                    tryDirection(-0.35, toCenterY) ||
                    tryDirection(0.0, toCenterY) ||
                    tryDirection(-1.0, toCenterY);
            }
            else if (myStrikerRole == "defender_close") {
                fixed =
                    tryDirection(-1.0, 0.35 * toCenterY) ||
                    tryDirection(-1.0, toCenterY) ||
                    tryDirection(-1.0, 0.0);
            }
            else if (myStrikerRole == "defender_far") {
                fixed =
                    tryDirection(0.35, toTouchlineY) ||
                    tryDirection(1.0, 0.0) ||
                    tryDirection(-1.0, toTouchlineY);
            }
            else if (myStrikerRole == "defender") {
                fixed =
                    tryDirection(-1.0, 0.0) ||
                    tryDirection(-1.0, toCenterY);
            }

            if (!fixed) {
                tryDirection(dx, dy) ||
                tryDirection(-cos(targetDir), -sin(targetDir)) ||
                tryDirection(0.0, toCenterY) ||
                tryDirection(0.0, toTouchlineY) ||
                tryDirection(-1.0, 0.0) ||
                tryDirection(1.0, 0.0);
            }
        };

        // Spacing between teammates to avoid collisions on the freekick line.
        const double teammateMinDist = 0.8;
        auto enforceTeammateSpacing = [&]() {
            for (int i = 0; i < HL_MAX_NUM_PLAYERS; ++i) {
                if (i == brain->config->playerId - 1) continue;
                const auto &status = brain->data->tmStatus[i];
                const double commAge = brain->msecsSince(status.timeLastCom);
                if (!status.isAlive) continue;
                if (brain->data->penalty[i] != PENALTY_NONE) continue;
                if (commAge > 1000.0) continue;

                double dx = targetPose.x - status.robotPoseToField.x;
                double dy = targetPose.y - status.robotPoseToField.y;
                double d = norm(dx, dy);
                if (d >= teammateMinDist) continue;

                double ux = dx;
                double uy = dy;
                if (d < 1e-6) {
                    ux = targetPose.x - ballPos.x;
                    uy = targetPose.y - ballPos.y;
                    d = norm(ux, uy);
                }
                if (d < 1e-6) {
                    ux = -1.0;
                    uy = 0.0;
                    d = 1.0;
                }

                targetPose.x = status.robotPoseToField.x + teammateMinDist * ux / d;
                targetPose.y = status.robotPoseToField.y + teammateMinDist * uy / d;
                targetPose.x = cap(targetPose.x, fieldMaxX, fieldMinX);
                targetPose.y = cap(targetPose.y, fieldMaxY, fieldMinY);
                targetPose.theta = atan2(ballPos.y - targetPose.y, ballPos.x - targetPose.x);
            }
        };

        // Goal-kick legality (Rule §16.2): unlike other opponent restarts, the
        // exclusion region is their entire penalty area. Preserve the role's Y
        // target and project only its X onto a field-size-derived safe line.
        auto enforceOutsideOpponentGoalKickPenaltyArea = [&]() {
            if (!opponentGoalKick) return;

            const double opponentPenaltyFrontX =
                fd.length / 2.0 - fd.penaltyAreaLength;
            const double safeX =
                opponentPenaltyFrontX - opponentGoalKickPenaltyMargin;
            const double safeHalfWidth =
                fd.penaltyAreaWidth / 2.0 + opponentGoalKickPenaltyMargin;

            if (
                targetPose.x > safeX
                && std::fabs(targetPose.y) <= safeHalfWidth
            ) {
                targetPose.x = safeX;
                targetPose.theta =
                    atan2(ballPos.y - targetPose.y, ballPos.x - targetPose.x);
            }
        };

        // 5v5 multi-role overrides
        if (brain->config->numOfPlayers >= 4) {
            const double goalX = -fd.length / 2.0;
            const double maxY = fd.width / 2.0 - 0.3;
            const double lateralLimit = fd.penaltyAreaWidth / 2.0 - 0.1;

            if (myStrikerRole == "support") {
                // Beside the ball, opposite to lead's lateral side, still inside the field.
                double sideSign = (ballPos.y >= 0.0) ? -1.0 : 1.0;
                targetPose.x = ballPos.x - 0.4;
                targetPose.y = ballPos.y + sideSign * 0.9;
                targetPose.x = cap(targetPose.x, fd.length / 2.0 - 0.3, -fd.length / 2.0 + 0.3);
                targetPose.y = cap(targetPose.y, maxY, -maxY);
                targetPose.theta = atan2(ballPos.y - targetPose.y, ballPos.x - targetPose.x);
            }
            else if (myStrikerRole == "defender_close") {
                // Sit between ball and our goal, at half-way (opponent half) or quarter (our half).
                double factor = (ballPos.x > 0.0) ? 0.5 : 0.25;
                double px = goalX + (ballPos.x - goalX) * factor;
                double py = (ballPos.y - 0.0) * factor;
                px = std::max(px, goalX + 0.8);
                py = cap(py, lateralLimit, -lateralLimit);
                targetPose.x = px;
                targetPose.y = py;
                targetPose.theta = atan2(ballPos.y - py, ballPos.x - px);
            }
            else if (myStrikerRole == "defender_far") {
                // Flank the ball on the side opposite to support, still inside the field.
                double sideSign = (ballPos.y >= 0.0) ? 1.0 : -1.0;
                targetPose.x = ballPos.x - 0.4;
                targetPose.y = ballPos.y + sideSign * 1.4;
                // Keep clearly inside the touchline (no outside-field placement).
                targetPose.y = cap(targetPose.y, maxY, -maxY);
                targetPose.x = std::max(targetPose.x, goalX + 0.5);
                targetPose.theta = atan2(ballPos.y - targetPose.y, ballPos.x - targetPose.x);
            }
            else if (myStrikerRole == "defender") {
                // 4-robot fallback single defender: deep cross-field y-keep.
                targetPose.x = -fd.length * 0.18;
                targetPose.y = cap(ballPos.y * 0.33, maxY, -maxY);
                targetPose.theta = atan2(ballPos.y - targetPose.y, ballPos.x - targetPose.x);
            }
            // else: "lead" keeps the default press-the-ball slot computed above.
        }
        else if (brain->config->numOfPlayers == 3 && brain->data->liveCount >= 2) {
            if (!brain->isPrimaryStriker()) {
                // Lateral support spacing scales with field width (adult=9m → 1.0m).
                const double lateralSeparation = 1.0 * fd.width / 9.0;
                targetPose.y = targetPose.y > 0
                    ? targetPose.y - lateralSeparation
                    : targetPose.y + lateralSeparation;
            }
        }

        // Rule enforcement order.
        //   3v3: only avoidance — keep behaviour close to Tianjin; with just 2
        //        field robots already split by ±lateralSeparation, spacing is
        //        not needed.
        //   5v5: avoid → space → avoid sandwich. Second avoidance recovers
        //        cases where spacing pushed back inside the ring.
        //   Opponent goal kick (all team sizes):
        //        ball radius → penalty boundary → spacing → penalty re-check.
        enforceOutsideAvoidanceRegion();
        if (opponentGoalKick) {
            enforceOutsideOpponentGoalKickPenaltyArea();
            enforceTeammateSpacing();
            enforceOutsideOpponentGoalKickPenaltyArea();
        }
        else if (brain->config->numOfPlayers >= 4) {
            enforceTeammateSpacing();
            enforceOutsideAvoidanceRegion();
        }
    }

    double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
    double deltaDir = toPInPI(targetPose.theta - robotPose.theta);
    brain->reportSetPlayTarget(dist, brain->tree->getEntry<bool>("odom_calibrated") &&
        (brain->tree->getEntry<bool>("ball_location_known") || brain->tree->getEntry<bool>("tm_ball_pos_reliable")));

    if (dist < 0.2 && fabs(deltaDir) < 0.1) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    if (!brain->get_parameter("obstacle_avoidance.enable_freekick_avoid").as_bool() || dist < 1.0 || _isInFinalAdjust) {
        _isInFinalAdjust = true; 
        auto targetPose_r = brain->data->field2robot(targetPose);

        double vx = targetPose_r.x;
        double vy = targetPose_r.y;
        double vtheta = brain->data->ball.yawToRobot * 4.0; 

        double linearFactor = 1 / (1 + exp(3 * (brain->data->ball.range * fabs(brain->data->ball.yawToRobot)) - 3)); 
        vx *= linearFactor;
        vy *= linearFactor;

        // Skip ball-avoidance for GK goal kick: the GK must walk toward the ball
        // to get behind it, so treating the ball as an obstacle causes strafing.
        const bool isGKGoalKickLocal = (
            brain->data->realGameSubState == "GOAL_KICK"
            && brain->tree->getEntry<std::string>("player_role") == "goal_keeper"
        );
        Line path = {robotPose.x, robotPose.y, targetPose.x, targetPose.y};
        if (!isGKGoalKickLocal && pointMinDistToLine(Point2D({ballPos.x, ballPos.y}), path) < 0.5 && brain->data->ball.range < 1.0) {
            vx = std::min(0.0, vx);
            vy = vy >= 0 ? vy + 0.1 : vy - 0.1;
        }

        double vxLimit, vyLimit;
        getInput("vx_limit", vxLimit);
        getInput("vy_limit", vyLimit);
        vx = cap(vx, vxLimit, -1.0);    
        vy = cap(vy, vyLimit, -vyLimit);    

        brain->client->setVelocity(vx, vy, vtheta, false, false, false);
        return NodeStatus::RUNNING;
    }

    double longRangeThreshold = 1.0;
    double turnThreshold = 0.4;
    double vxLimit = 0.6;
    double vyLimit = 0.5;
    double vthetaLimit = 1.5;
    bool avoidObstacle = true;
    brain->client->moveToPoseOnField3(
        targetPose.x, targetPose.y, targetPose.theta,
        longRangeThreshold, turnThreshold,
        vxLimit, vyLimit, vthetaLimit,
        0.2, 0.2, 0.1, avoidObstacle
    );

    return NodeStatus::RUNNING;
}


void GoToFreekickPosition::onHalted() {
    // brain->log->log("debug/freekick_position/onHault", rerun::TextLog(format("stage OnHalted")));
}


NodeStatus GoToGoalBlockingPosition::tick() {
    auto log = [=](string msg) {
        // brain->log->setTimeNow();
        // brain->log->log("debug/GoToGoalBlockingPosition", rerun::TextLog(msg));
    };
    log("GoToGoalBlockingPosition ticked");

    // brain->log->setTimeNow();
    // brain->log->log("tree/GoToGoalBlockingPosition", rerun::TextLog("GoToGoalBlockingPosition tick"));
    
    double distTolerance = getInput<double>("dist_tolerance").value();
    double thetaTolerance = getInput<double>("theta_tolerance").value();
    double distToGoalline = getInput<double>("dist_to_goalline").value();

    auto fd = brain->config->fieldDimensions;
    auto ballPos = brain->data->ball.posToField;
    auto robotPose = brain->data->robotPoseToField;

    string curRole = brain->tree->getEntry<string>("player_role");

    Pose2D targetPose;
    // Striker backoff (1.5m on adult) scales with field length.
    const double strikerBackoff = 1.5 * fd.length / 14.0;
    targetPose.x = curRole == "striker" ? (std::max(- fd.length / 2.0 + distToGoalline, ballPos.x - strikerBackoff))
            : (- fd.length / 2.0 + distToGoalline);
    if (ballPos.x + fd.length / 2.0 < distToGoalline) {
        targetPose.y = curRole == "striker" ? (ballPos.y > 0 ? fd.goalWidth / 2.0 : -fd.goalWidth / 2.0)
            : (ballPos.y > 0 ? fd.goalWidth / 4.0 : -fd.goalWidth / 4.0);
    } else {
        targetPose.y = ballPos.y * distToGoalline / (ballPos.x + fd.length / 2.0);
        targetPose.y = curRole == "striker" ? (cap(targetPose.y, fd.goalWidth / 2.0, -fd.goalWidth / 2.0))
            : (cap(targetPose.y, fd.penaltyAreaWidth/ 2.0, -fd.penaltyAreaWidth / 2.0));
    }

    // Shared with the movement section below
    bool   incoming = false;
    double t_hit    = 0.0;

    { // Velocity-based goal-line intercept (goal keeper only)
        const double baseTargetY = targetPose.y;
        double targetY = baseTargetY;

        // Lowered from 0.25 — react to slow shots too
        const double incoming_vx_min = 0.15;
        static bool hasSmoothY = false;
        static double smoothY = 0.0;

        if (
            curRole == "goal_keeper"
            && brain->tree->getEntry<bool>("ball_location_known")
            && brain->data->ballVelValid
        ) {
            const double vx_f = brain->data->ballVelToField.x;
            const double vy_f = brain->data->ballVelToField.y;
            const double x_block = -fd.length / 2.0 + distToGoalline;

            if (vx_f < -incoming_vx_min) {
                t_hit = (x_block - ballPos.x) / vx_f;
                if (t_hit > 0.0) { // ball hasn't passed the block line yet
                    incoming = true;
                    double y_hit = ballPos.y + vy_f * t_hit;
                    y_hit = cap(y_hit, fd.goalWidth / 2.0, -fd.goalWidth / 2.0);

                    // React faster the less time we have
                    const double beta = (t_hit < 1.0) ? 0.7 : (t_hit < 2.0) ? 0.5 : 0.35;
                    if (!hasSmoothY) { smoothY = y_hit; hasSmoothY = true; }
                    else { smoothY = beta * y_hit + (1.0 - beta) * smoothY; }
                    targetY = smoothY;

                    // Pull keeper toward goal line as urgency grows:
                    //   t_hit >= 2s   → stand at distToGoalline (no change)
                    //   t_hit → 0     → stand 0.2m from goal line (diagonal retreat)
                    const double urgency = cap(1.0 - t_hit / 2.0, 1.0, 0.0);
                    targetPose.x = -fd.length / 2.0
                                 + distToGoalline * (1.0 - urgency)
                                 + 0.2 * urgency;

                    brain->log->setTimeNow();
                    brain->log->log("debug/goalie_block/incoming", rerun::Scalar(1.0));
                    brain->log->log("debug/goalie_block/t_hit", rerun::Scalar(t_hit));
                    brain->log->log("debug/goalie_block/urgency", rerun::Scalar(urgency));
                    brain->log->log("debug/goalie_block/y_hit", rerun::Scalar(y_hit));
                    brain->log->log("debug/goalie_block/y_cmd", rerun::Scalar(targetY));
                    brain->log->log("debug/goalie_block/target_x", rerun::Scalar(targetPose.x));
                    brain->log->log("debug/goalie_block/ball_vx", rerun::Scalar(vx_f));
                    brain->log->log("debug/goalie_block/ball_vy", rerun::Scalar(vy_f));
                    brain->log->log("debug/goalie_block/ball_speed", rerun::Scalar(brain->data->ballSpeedToField));

                    auto marker = brain->log->circle(targetPose.x, -targetY, 0.15);
                    brain->log->log(
                        "field/goalie_block_target",
                        rerun::LineStrips2D(rerun::Collection<rerun::components::LineStrip2D>({marker}))
                            .with_radii(0.02)
                            .with_colors(0x00FFFFFF));
                    brain->log->logToScreen(
                        "tree/GoalieBlock",
                        format("incoming:1 t_hit:%.2f y:%.2f urg:%.2f", t_hit, targetY, urgency),
                        0x00FFFFFF);
                }
            } else {
                // Ball not incoming (stationary, slow, or moving away) — normal tracking
                hasSmoothY = false;
                smoothY = 0.0;
                targetY = baseTargetY;
                brain->log->setTimeNow();
                brain->log->log("debug/goalie_block/incoming", rerun::Scalar(0.0));
            }
        } else {
            hasSmoothY = false;
            smoothY = 0.0;
            brain->log->setTimeNow();
            brain->log->log("debug/goalie_block/incoming", rerun::Scalar(0.0));
        }

        targetPose.y = targetY;
    }

    double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);

    // if ( // 认为到达了⽬标位置
    //     dist < distTolerance
    //     && fabs(brain->data->ball.yawToRobot) < thetaTolerance
    // ) {
    //     brain->client->setVelocity(0, 0, 0);
    //     return NodeStatus::SUCCESS;
    // }

    if (!incoming) {
        if (dist < distTolerance && fabs(brain->data->ball.yawToRobot) < thetaTolerance) {
            brain->client->setVelocity(0, 0, 0);
            return NodeStatus::SUCCESS;
        }
    }

    auto targetPose_r = brain->data->field2robot(targetPose);
    double vx = targetPose_r.x;
    double vy = targetPose_r.y;
    double vtheta = brain->data->ball.yawToRobot * 4.0;

    double vxLimit, vyLimit;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    // vx = cap(vx, vxLimit, -vxLimit);
    // vy = cap(vy, vyLimit, -vyLimit);

    if (incoming && t_hit > 0.05 && dist > 0.05) {
        // Urgency-tiered speed: arrive at the intercept before the ball does
        const double required_speed = dist / t_hit;
        double speed_floor, speed_ceil;
        if (t_hit < 1.0) {
            speed_floor = 0.8; speed_ceil = 1.5;
            vxLimit = std::max(vxLimit, 1.2);
            vyLimit = std::max(vyLimit, 1.0);
        } else if (t_hit < 2.0) {
            speed_floor = 0.5; speed_ceil = 1.2;
            vxLimit = std::max(vxLimit, 1.0);
            vyLimit = std::max(vyLimit, 0.8);
        } else {
            speed_floor = 0.3; speed_ceil = 0.8;
        }
        const double intercept_speed = cap(required_speed, speed_ceil, speed_floor);
        const double dir_to_target = std::atan2(targetPose_r.y, targetPose_r.x);
        vx = intercept_speed * std::cos(dir_to_target);
        vy = intercept_speed * std::sin(dir_to_target);

        brain->log->setTimeNow();
        brain->log->log("debug/goalie_block/intercept_speed", rerun::Scalar(intercept_speed));
        brain->log->log("debug/goalie_block/required_speed", rerun::Scalar(required_speed));
    }

    vx = cap(vx, vxLimit, -vxLimit);
    vy = cap(vy, vyLimit, -vyLimit);

    brain->client->setVelocity(vx, vy, vtheta, false, false, false);

    // Always SUCCESS: this is a SyncActionNode and BT throws LogicError if a
    // SyncActionNode ever returns RUNNING. The parent ReactiveSequence re-ticks
    // this node every cycle anyway, so "keep re-ticking during intercept" is
    // already covered without us returning RUNNING here.
    return NodeStatus::SUCCESS;
}

// NodeStatus Assist::tick()
// {
//     double distTolerance = getInput<double>("dist_tolerance").value();
//     double thetaTolerance = getInput<double>("theta_tolerance").value();
//     double distToGoalline = getInput<double>("dist_to_goalline").value();

//     auto fd        = brain->config->fieldDimensions;
//     auto ballPos   = brain->data->ball.posToField;
//     auto robotPose = brain->data->robotPoseToField;

//     int selfIdx     = brain->config->playerId - 1;
//     int attacker_id = -1, shadow_id = -1;

//     // read attacker/shadow chosen by StrikerDecide
//     try {
//         attacker_id = brain->tree->getEntry<int>("attacker_id");
//         shadow_id   = brain->tree->getEntry<int>("shadow_id");
//     } catch (...) {
//         attacker_id = -1; shadow_id = -1;
//     }

//     bool iAmShadow   = (selfIdx == shadow_id);
//     Pose2D targetPose{ robotPose.x, robotPose.y, robotPose.theta };

//     if (iAmShadow && attacker_id >= 0) {
//         // 1 m behind attacker along (attacker->ball), plus 1 m toward center line
//         auto atkSt  = brain->data->tmStatus[attacker_id];
//         Pose2D atk  = atkSt.robotPoseToField;

//         double dir_ab = std::atan2(ballPos.y - atk.y, ballPos.x - atk.x);

//         targetPose.x = atk.x - 1.0 * std::cos(dir_ab);
//         targetPose.y = atk.y - 1.0 * std::sin(dir_ab);

//         double centerStep = (atk.y > 0 ? -1.0 : +1.0);
//         if (std::fabs(atk.y) < 1.0) centerStep = (atk.y > 0 ? -std::fabs(atk.y) : +std::fabs(atk.y));
//         targetPose.y += centerStep;

//         targetPose.theta = std::atan2(ballPos.y - targetPose.y, ballPos.x - targetPose.x);

//         targetPose.x = cap(targetPose.x,  fd.length/2.0 - 0.5, -fd.length/2.0 + distToGoalline);
//         targetPose.y = cap(targetPose.y,  fd.width/2.0  - 0.1, -fd.width/2.0  + 0.1);
//     } else {
//         // legacy assist fallback (kept)
//         bool has2Assists = false;
//         bool isSecondary = false;

//         for (int i = 0; i < HL_MAX_NUM_PLAYERS; ++i) {
//             if (i == selfIdx) continue;
//             auto tm = brain->data->tmStatus[i];
//             if (!tm.isAlive) continue;
//             if (tm.isLead)   continue;
//             if (tm.role != "striker") continue;
//             has2Assists = true;
//             if (tm.robotPoseToField.x > robotPose.x) isSecondary = true;
//         }

//         targetPose.x = isSecondary ? ballPos.x - 4.0 : ballPos.x - 2.0;
//         targetPose.x = std::max(targetPose.x, - fd.length / 2.0 + distToGoalline);
//         targetPose.y = ballPos.y * (targetPose.x + fd.length / 2.0) / (ballPos.x + fd.length / 2.0);
//         if (has2Assists) targetPose.y += isSecondary ? -0.5 : 0.5;
//         targetPose.theta = std::atan2(ballPos.y - targetPose.y, ballPos.x - targetPose.x);
//     }

//     // Arrived?
//     double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
//     if (dist < distTolerance && std::fabs(brain->data->ball.yawToRobot) < thetaTolerance) {
//         brain->client->setVelocity(0, 0, 0);
//         return NodeStatus::SUCCESS;
//     }

//     // Move with your existing pattern
//     auto target_r = brain->data->field2robot(targetPose);
//     double targetDir = std::atan2(target_r.y, target_r.x);
//     double ballYaw = brain->data->ball.yawToRobot;

//     bool avoidObstacle;
//     brain->get_parameter("obstacle_avoidance.avoid_during_chase", avoidObstacle);
//     double oaSafeDist;
//     brain->get_parameter("obstacle_avoidance.chase_ao_safe_dist", oaSafeDist);

//     double vx, vy, vtheta;
//     double distToObstacle = brain->distToObstacle(targetDir);

//     if (avoidObstacle && distToObstacle < oaSafeDist) {
//         auto avoidDir = brain->calcAvoidDir(targetDir, oaSafeDist);
//         const double speed = 0.5;
//         vx = speed * std::cos(avoidDir);
//         vy = speed * std::sin(avoidDir);
//         vtheta = ballYaw;
//     } else {
//         vx = target_r.x;
//         vy = target_r.y;
//         vtheta = ballYaw * 4.0;
//     }

//     double vxLimit, vyLimit;
//     getInput("vx_limit", vxLimit);
//     getInput("vy_limit", vyLimit);
//     vx = cap(vx, vxLimit, -1.0);
//     vy = cap(vy, vyLimit, -vyLimit);

//     brain->client->setVelocity(vx, vy, vtheta, false, false, false);
//     return NodeStatus::SUCCESS;
// }

NodeStatus Assist::tick() {
    auto log = [=](string msg) {
        brain->log->setTimeNow();
        brain->log->log("debug/Assist", rerun::TextLog(msg));
    };
    log("ticked");

    double distTolerance = getInput<double>("dist_tolerance").value();
    double thetaTolerance = getInput<double>("theta_tolerance").value();
    double distToGoalline = getInput<double>("dist_to_goalline").value();

    auto fd = brain->config->fieldDimensions; //dimension of the field
    auto ballPos = brain->data->ball.posToField;
    auto robotPose = brain->data->robotPoseToField;
    string curRole = brain->tree->getEntry<string>("player_role"); //current role
    int selfIdx = brain->config->playerId - 1;
    int leadIdx = brain->tree->getEntry<int>("lead_striker_id");
    string myStrikerRole = brain->tree->getEntry<string>("my_striker_role");

    Pose2D targetPose;

    // ---- 5v5 support: trail the lead striker (K1 4v4 behaviour) ----
    // Target = 1m behind the lead (toward our goal), shifted toward centerline.
    // Based on LEAD position so support sets up as a back-pass / cover outlet
    // for the lead, independent of how aggressively the lead is chasing.
    if (myStrikerRole == "support" && leadIdx >= 0 && leadIdx != selfIdx) {
        const auto &leadS = brain->data->tmStatus[leadIdx];
        const auto &leadPos = leadS.robotPoseToField;

        double tx = leadPos.x - 1.0;

        double ty;
        const double CENTER_EPS = 0.25; // "near centerline" threshold
        if (std::fabs(leadPos.y) >= CENTER_EPS) {
            ty = (leadPos.y > 0.0) ? (leadPos.y - 1.0) : (leadPos.y + 1.0);
        } else {
            // lead already near centerline: nudge ±0.5 m to OUR current side (stable)
            ty = leadPos.y + (robotPose.y >= 0.0 ? -0.5 : +0.5);
        }

        // Stay inside field
        const double yMargin = 0.2;
        ty = std::clamp(ty, -fd.width / 2.0 + yMargin, fd.width / 2.0 - yMargin);
        // Don't drop into our own goal area
        tx = std::max(tx, -fd.length / 2.0 + distToGoalline);

        targetPose.x = tx;
        targetPose.y = ty;
        targetPose.theta = brain->data->robotBallAngleToField; // face ball

        log(format("Support trail: lead=(%.2f,%.2f) target=(%.2f,%.2f)",
                   leadPos.x, leadPos.y, tx, ty));
    }
    // ---- Legacy 3v3 assist behaviour (fallback when no lead info) ----
    else {
        bool isSecondary = false;
        bool has2Assists = false;
        for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
            if (i == selfIdx) continue;

            auto tmStatus = brain->data->tmStatus[i];
            if (!tmStatus.isAlive) continue;
            if (tmStatus.isLead) continue;
            if (tmStatus.role != "striker") continue;

            has2Assists = true;
            if (tmStatus.robotPoseToField.x > robotPose.x) {
                isSecondary = true;
            }
        }

        // Adult-tuned offsets (4.0/2.0m back, ±0.5m lane) scaled to field size.
        const double assistLengthScale = fd.length / 14.0;
        const double assistLaneOffset  = 0.5 * fd.width / 9.0;
        targetPose.x = isSecondary ? ballPos.x - 4.0 * assistLengthScale
                                   : ballPos.x - 2.0 * assistLengthScale;
        targetPose.x = max(targetPose.x, - fd.length / 2.0 + distToGoalline);
        targetPose.y = ballPos.y * (targetPose.x + fd.length / 2.0) / (ballPos.x + fd.length / 2.0);
        if (has2Assists) {
            targetPose.y += isSecondary ? -assistLaneOffset : assistLaneOffset;
        }
        targetPose.theta = brain->data->robotBallAngleToField;
    }


    double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
    if ( 
        dist < distTolerance
        && fabs(brain->data->ball.yawToRobot) < thetaTolerance
    ) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    double vx, vy, vtheta;
    auto targetPose_r = brain->data->field2robot(targetPose);
    double targetDir = atan2(targetPose_r.y, targetPose_r.x);
    double distToObstacle = brain->distToObstacle(targetDir);

    bool avoidObstacle;
    brain->get_parameter("obstacle_avoidance.avoid_during_chase", avoidObstacle);
    double oaSafeDist;
    brain->get_parameter("obstacle_avoidance.chase_ao_safe_dist", oaSafeDist);

    if (avoidObstacle && distToObstacle < oaSafeDist) {
        log("avoid obstacle");
        auto avoidDir = brain->calcAvoidDir(targetDir, oaSafeDist);
        const double speed = 0.5;
        vx = speed * cos(avoidDir);
        vy = speed * sin(avoidDir);
        vtheta = brain->data->ball.yawToRobot;
    } else {
        vx = targetPose_r.x;
        vy = targetPose_r.y;
        vtheta = brain->data->ball.yawToRobot * 4.0; 
    }


    double vxLimit, vyLimit;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    vx = cap(vx, vxLimit, -1.0);     
    vy = cap(vy, vyLimit, -vyLimit);     
    

    brain->client->setVelocity(vx, vy, vtheta, false, false, false);
    return NodeStatus::SUCCESS;
}


// NodeStatus Assist::tick() {
//     auto log = [=](string msg) {
//         brain->log->setTimeNow();
//         brain->log->log("debug/Assist", rerun::TextLog(msg));
//     };
//     log("ticked");

//     double distTolerance = getInput<double>("dist_tolerance").value();
//     double thetaTolerance = getInput<double>("theta_tolerance").value();
//     double distToGoalline = getInput<double>("dist_to_goalline").value();

//     auto fd = brain->config->fieldDimensions; //dimension of the field
//     auto ballPos = brain->data->ball.posToField; 
//     auto robotPose = brain->data->robotPoseToField;
//     string curRole = brain->tree->getEntry<string>("player_role"); //current role

//     bool isSecondary = false; 
//     bool has2Assists = false;
//     int selfIdx = brain->config->playerId - 1;
//     for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
//         if (i == selfIdx) continue; 

//         auto tmStatus = brain->data->tmStatus[i];
//         if (!tmStatus.isAlive) continue; 
//         if (tmStatus.isLead) continue; 
//         if (tmStatus.role != "striker") continue; 

//         has2Assists = true;
//         log("2 assists found");
//         if (tmStatus.robotPoseToField.x > robotPose.x) {
//             log("i am secondary");
//             isSecondary = true; 
//         }
//     }
//     log(format("has2Assists: %d, isSecondary: %d", has2Assists, isSecondary));


//     Pose2D targetPose;
//     targetPose.x = isSecondary ? ballPos.x - 4.0 : ballPos.x - 2.0;
//     targetPose.x = max(targetPose.x, - fd.length / 2.0 + distToGoalline); 
//     targetPose.y = ballPos.y * (targetPose.x + fd.length / 2.0) / (ballPos.x + fd.length / 2.0); 
//     if (has2Assists) { 
//         targetPose.y += isSecondary ? - 0.5 : 0.5;
//     }


//     double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
//     if ( 
//         dist < distTolerance
//         && fabs(brain->data->ball.yawToRobot) < thetaTolerance
//     ) {
//         brain->client->setVelocity(0, 0, 0);
//         return NodeStatus::SUCCESS;
//     }

//     double vx, vy, vtheta;
//     auto targetPose_r = brain->data->field2robot(targetPose);
//     double targetDir = atan2(targetPose_r.y, targetPose_r.x);
//     double distToObstacle = brain->distToObstacle(targetDir);

//     bool avoidObstacle;
//     brain->get_parameter("obstacle_avoidance.avoid_during_chase", avoidObstacle);
//     double oaSafeDist;
//     brain->get_parameter("obstacle_avoidance.chase_ao_safe_dist", oaSafeDist);

//     if (avoidObstacle && distToObstacle < oaSafeDist) {
//         log("avoid obstacle");
//         auto avoidDir = brain->calcAvoidDir(targetDir, oaSafeDist);
//         const double speed = 0.5;
//         vx = speed * cos(avoidDir);
//         vy = speed * sin(avoidDir);
//         vtheta = brain->data->ball.yawToRobot;
//     } else {
//         vx = targetPose_r.x;
//         vy = targetPose_r.y;
//         vtheta = brain->data->ball.yawToRobot * 4.0; 
//     }


//     double vxLimit, vyLimit;
//     getInput("vx_limit", vxLimit);
//     getInput("vy_limit", vyLimit);
//     vx = cap(vx, vxLimit, -1.0);     
//     vy = cap(vy, vyLimit, -vyLimit);     
    

//     brain->client->setVelocity(vx, vy, vtheta, false, false, false);
//     return NodeStatus::SUCCESS;
// }


NodeStatus Adjust::tick()
{
    auto log = [=](string msg) { 
        brain->log->setTimeNow();
        brain->log->log("debug/adjust5", rerun::TextLog(msg)); 
    };
    log("enter");

    if (!brain->tree->getEntry<bool>("ball_location_known"))
        return NodeStatus::SUCCESS;

    // -------- Inputs --------
    double turnThreshold, vxLimit, vyLimit, vthetaLimit, range, st_far, st_near, vtheta_factor, NEAR_THRESHOLD;
    getInput("near_threshold", NEAR_THRESHOLD);
    getInput("tangential_speed_far", st_far);
    getInput("tangential_speed_near", st_near);
    getInput("vtheta_factor", vtheta_factor);
    getInput("turn_threshold", turnThreshold);
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    getInput("vtheta_limit", vthetaLimit);
    getInput("range", range);

    double NO_TURN_THRESHOLD, TURN_FIRST_THRESHOLD;
    getInput("no_turn_threshold", NO_TURN_THRESHOLD);
    getInput("turn_first_threshold", TURN_FIRST_THRESHOLD);

    double kp_r, kd_r, sr_max_cap, kd_angular, kp_angular;
    getInput("kp_radial",   kp_r);
    getInput("kd_radial",   kd_r);
    getInput("sr_max",      sr_max_cap);
    getInput("kp_angular", kp_angular);
    getInput("kd_angular", kd_angular);

    // ---- Level 1: re-entry safety ----
    // If Adjust hasn't ticked for >200 ms (chase/retreat interrupted us), stored
    // _lastR / _lastDeltaDir are stale — reset from live values so the first
    // tick after re-entry uses P-only, then D kicks in on the next measurement.
    auto now = brain->get_clock()->now();
    double dt_tick_ms =
        (_lastTickTime.nanoseconds() == 0) ? 0.0 : brain->msecsSince(_lastTickTime);
    const bool fresh_entry = (dt_tick_ms == 0.0 || dt_tick_ms > 200.0);
    if (fresh_entry) {
        _lastR = brain->data->ball.range;
        _lastDeltaDir = toPInPI(brain->data->kickDir - brain->data->robotBallAngleToField);
        _timeLastRChange = now;
        _timeLastDeltaDirChange = now;
        _dR_dt_held = 0.0;
        _dTheta_dt_held = 0.0;
    }

    log(format("ballX: %.1f ballY: %.1f ballYaw: %.1f",
               brain->data->ball.posToRobot.x,
               brain->data->ball.posToRobot.y,
               brain->data->ball.yawToRobot));

    // -------- State --------
    double vx = 0, vy = 0, vtheta = 0;
    double kickDir  = brain->data->kickDir;
    double dir_rb_f = brain->data->robotBallAngleToField; 
    double deltaDir = toPInPI(kickDir - dir_rb_f);
    double ballRange = brain->data->ball.range;
    double ballYaw   = brain->data->ball.yawToRobot;

    // -------- Foot offset --------
    // Feed the controller a "virtual ball" shifted LEFT by footOffset in the
    // robot frame. The existing logic centers that virtual ball on the body, so
    // the real ball settles footOffset to the right -> in front of the right
    // foot. (+ = stand left of ball for RIGHT-foot kick, - = LEFT-foot, 0 = body center.)
    double footOffset = 0.0;
    getInput("foot_offset", footOffset);
    if (footOffset != 0.0) {
        double bx = brain->data->ball.posToRobot.x;
        double by = brain->data->ball.posToRobot.y + footOffset;
        ballRange = norm(bx, by);
        ballYaw   = atan2(by, bx);
        log(format("foot_offset: %.2f -> ballYaw: %.2f ballRange: %.2f", footOffset, ballYaw, ballRange));
    }

    double R = ballRange;
    double r = range;

    // ---- Level 1: measurement-driven radial PD ----
    // XXX          ↓↓ it does not. it runs at ~15hz.
    // Vision runs ~30 Hz, brain ~100 Hz. Only refresh dR/dt when R actually
    // changes; between measurements, decay the held value so a stale reading
    // can't dominate. Symmetric so we push out when too close, pull in when far.
    constexpr double R_EPS = 1e-4;           // ~0.1 mm change counts as new measurement
    constexpr double DR_DT_CLAMP = 2.0;      // m/s — physical cap
    constexpr double DECAY_PER_TICK = 0.92;  // ~50 ms half-life at 100 Hz

    if (std::fabs(R - _lastR) > R_EPS) {
        double dt_meas = brain->msecsSince(_timeLastRChange) / 1000.0;
        if (dt_meas > 1e-3) {
            double dR_dt_new = (R - _lastR) / dt_meas;
            dR_dt_new = cap(dR_dt_new, DR_DT_CLAMP, -DR_DT_CLAMP);
            _dR_dt_held = 0.5 * dR_dt_new + 0.5 * _dR_dt_held;
        }
        _lastR = R;
        _timeLastRChange = now;
    } else {
        _dR_dt_held *= DECAY_PER_TICK;
    }

    double sr = kp_r * (R - r) + kd_r * _dR_dt_held;
    sr = cap(sr, sr_max_cap, -sr_max_cap);

    log(format("R: %.2f r: %.2f sr: %.2f dR_dt: %.2f (held)", R, r, sr, _dR_dt_held));
    log(format("deltaDir = %.1f", deltaDir));

    // -------- CHANGED: Error-based tangential speed --------
    const double ST_MAX = st_far;
    const double ST_MIN = st_near;

    // ---- Level 1: measurement-driven angular D damping ----
    // Same change-detection + hold-with-decay pattern as radial. Damps the
    // orbit speed as alignment closes on kickDir so we don't overshoot.
    constexpr double THETA_EPS = 1e-3;         // ~0.06° = new measurement
    constexpr double DTHETA_DT_CLAMP = 3.0;    // rad/s cap — catches localization snaps

    double delta_change = toPInPI(deltaDir - _lastDeltaDir);
    if (std::fabs(delta_change) > THETA_EPS) {
        double dt_meas_a = brain->msecsSince(_timeLastDeltaDirChange) / 1000.0;
        if (dt_meas_a > 1e-3) {
            double dTheta_dt_new = delta_change / dt_meas_a;
            dTheta_dt_new = cap(dTheta_dt_new, DTHETA_DT_CLAMP, -DTHETA_DT_CLAMP);
            _dTheta_dt_held = 0.5 * dTheta_dt_new + 0.5 * _dTheta_dt_held;
        }
        _lastDeltaDir = deltaDir;
        _timeLastDeltaDirChange = now;
    } else {
        _dTheta_dt_held *= DECAY_PER_TICK;
    }

    double st_p = -deltaDir * kp_angular;
    double st_d = -_dTheta_dt_held * kd_angular;
    double st = st_p + st_d;
    st = cap(st, ST_MAX, -ST_MAX);

    log(format("dTh_dt: %.2f (held) damp: %.2f st: %.2f",
               _dTheta_dt_held, st));

    // -------- Compose velocities in robot frame --------
    double theta_robot_f = brain->data->robotPoseToField.theta; 
    double thetat_r = dir_rb_f + M_PI / 2 - theta_robot_f; 
    double thetar_r = dir_rb_f - theta_robot_f; 

    vx = st * std::cos(thetat_r) + sr * std::cos(thetar_r); 
    vy = st * std::sin(thetat_r) + sr * std::sin(thetar_r); 

    // Rotation toward ball bearing
    vtheta  = ballYaw * vtheta_factor; 
    if (std::fabs(ballYaw) < NO_TURN_THRESHOLD) vtheta = 0.0;

    // -------- CHANGED: rarer rotate-first freeze --------
    bool need_rotate_first =
        (std::fabs(ballYaw) > TURN_FIRST_THRESHOLD) &&
        (std::fabs(deltaDir) < M_PI / 6) &&
        (ballRange > r + 0.30);

    if (need_rotate_first) {
        vx = 0;
        vy = 0;
    }

    // ============================================================
    // CHANGE: Derive the "front/behind" and "near/side" gates
    // ------------------------------------------------------------
    // x_rb is the projection of (robot->ball) on kick axis: ball_x - robot_x
    const double x_rb = R * std::cos(deltaDir);
    const bool   IS_FRONT = (x_rb >= 0.0);
    const bool   IS_BEHIND = !IS_FRONT;
    // "near" gate as in your note (keep current CRAB_EXTRA band)
    const double CRAB_EXTRA     = 0.20;
    const bool   IS_NEAR_RADIUS = (ballRange < range + CRAB_EXTRA);
    // "side >= 30deg" gate using TURN_FIRST_THRESHOLD (your 30°)
    const double CRAB_YAW_FAST  = TURN_FIRST_THRESHOLD;
    const bool   IS_SIDE_30 = (std::fabs(ballYaw) > CRAB_YAW_FAST);
    // Kick-axis angle in robot frame, for backing up along -X_kick
    const double theta_kick_r = kickDir - theta_robot_f;

    log(format("gates: x_rb=%.2f front=%d behind=%d near=%d side30=%d",
               x_rb, (int)IS_FRONT, (int)IS_BEHIND, (int)IS_NEAR_RADIUS, (int)IS_SIDE_30));
    // ============================================================

    // ============================================================
    // CHANGE: Priority 1 — "Behind → go back until x_rb >= 0.5"
    // ------------------------------------------------------------
    // If the ball is behind along kick axis, force a back-up along -X_kick
    // until we are at least 0.5 m behind the ball on that axis.
    if (x_rb < -0.5) {                    // keep backing until 0.5 m behind
    const double back_spd = std::max(0.35, st_near);
    vx = -back_spd * std::cos(theta_kick_r);
    vy = -back_spd * std::sin(theta_kick_r);
    log("mode: BACKUP (ball behind >=0.5)");
    }
    else {
    // ============================================================
    // CHANGE: Priority 2 — "In penalty area + aligned with goal + ball front → shoot straight"
    // ------------------------------------------------------------
    // When robot enters penalty area, is aligned with goal (within goal width D=2.6m),
    // and ball is in front, skip crabwalk and go straight to shoot.
    auto fd = brain->config->fieldDimensions;
    auto robotPose = brain->data->robotPoseToField;
    const double PENALTY_AREA_START_X = fd.length / 2.0 - fd.penaltyAreaLength;
    const double GOAL_WIDTH_HALF = fd.goalWidth / 2.0;  // D/2 = 2.6/2 = 1.3m
    const bool IN_PENALTY_AREA = (robotPose.x >= PENALTY_AREA_START_X && robotPose.x <= fd.length / 2.0);
    const bool ALIGNED_WITH_GOAL = (std::fabs(robotPose.y) <= GOAL_WIDTH_HALF);
    const bool BALL_IN_FRONT = (brain->data->ball.posToRobot.x > 0);
    
    bool skip_crabwalk_for_penalty = (IN_PENALTY_AREA && ALIGNED_WITH_GOAL && BALL_IN_FRONT);
    
    if (skip_crabwalk_for_penalty) {
        // Skip crabwalk, use NORMAL mode (already computed velocities above)
        log(format("mode: PENALTY_STRAIGHT (penalty=%d aligned=%d front=%d)", 
                   (int)IN_PENALTY_AREA, (int)ALIGNED_WITH_GOAL, (int)BALL_IN_FRONT));
    }
    // ============================================================
    // CHANGE: Priority 3 — Crabwalk only when Near AND Side AND Front (but NOT in penalty area)
    // ------------------------------------------------------------
    // This prevents over-crabwalking and stops side-shuffling that can nudge
    // the ball toward our own goal when we're not yet behind it.
    else if (!need_rotate_first && IS_FRONT && IS_NEAR_RADIUS && IS_SIDE_30 && std::fabs(ballYaw) < 0.8
             && sr >= 0.0)  // Level 1: skip crabwalk when PD wants to back off
    {
        const double VY_BASE        = std::max(0.35, st_near);
        const double VY_GAIN        = 1.2;
        const double VX_KEEP        = 0.25;

        vtheta = 0.0; // keep body fixed while shuffling
        double vy_cmd = (ballYaw > 0 ? 1.0 : -1.0) * (VY_BASE + VY_GAIN * std::fabs(ballYaw));
        vy = cap(vy_cmd, vyLimit, -vyLimit);

        double vx_bias = std::max(0.15, std::min(VX_KEEP, sr));
        vx = cap(vx_bias, vxLimit, 0.0);

        log("mode: CRABWALK (near + side + front)"); // CHANGE: log mode
    }
    else {
        // Otherwise we stay in NORMAL ADJUST (already computed above)
        log("mode: NORMAL"); // CHANGE: log mode
    }
    } // end of else block for Priority 1 (BACKUP)
    // ============================================================

    // -------- Caps --------
    vx     = cap(vx,     vxLimit,  -vxLimit);
    vy     = cap(vy,     vyLimit,  -vyLimit);
    vtheta = cap(vtheta, vthetaLimit, -vthetaLimit);

    // -------- OPTIONAL: Slew limits --------
    static double last_vx = 0, last_vy = 0, last_vtheta = 0;
    auto slew = [](double target, double prev, double max_step) {
        double dv = target - prev;
        if (dv >  max_step) return prev + max_step;
        if (dv < -max_step) return prev - max_step;
        return target;
    };
    const double MAX_DVX  = 0.20;  // m/s per tick
    const double MAX_DVY  = 0.30;  // m/s per tick
    const double MAX_DVTH = 0.60;  // rad/s per tick
    vx     = slew(vx,     last_vx,     MAX_DVX);
    vy     = slew(vy,     last_vy,     MAX_DVY);
    vtheta = slew(vtheta, last_vtheta, MAX_DVTH);
    last_vx = vx; last_vy = vy; last_vtheta = vtheta;

    // -------- Send --------
    log(format("vx: %.1f vy: %.1f vtheta: %.1f", vx, vy, vtheta));
    _lastTickTime = now;  // Level 1: for next tick's re-entry gap check
    brain->client->setVelocity(vx, vy, vtheta);
    return NodeStatus::SUCCESS;
}


// NodeStatus Adjust::tick()
// {
//     auto log = [=](string msg) { 
//         brain->log->setTimeNow();
//         brain->log->log("debug/adjust5", rerun::TextLog(msg)); 
//     };
//     log("enter");

//     if (!brain->tree->getEntry<bool>("ball_location_known"))
//     {
//         // Mirror SimpleChase behaviour: explicitly stop the robot when the ball is lost.
//         brain->client->setVelocity(0, 0, 0);
//         return NodeStatus::SUCCESS;
//     }

//     // -------- Inputs --------
//     double turnThreshold, vxLimit, vyLimit, vthetaLimit, range, st_far, st_near, vtheta_factor, NEAR_THRESHOLD;
//     getInput("near_threshold", NEAR_THRESHOLD);
//     getInput("tangential_speed_far", st_far);
//     getInput("tangential_speed_near", st_near);
//     getInput("vtheta_factor", vtheta_factor);
//     getInput("turn_threshold", turnThreshold);
//     getInput("vx_limit", vxLimit);
//     getInput("vy_limit", vyLimit);
//     getInput("vtheta_limit", vthetaLimit);
//     getInput("range", range);

//     double NO_TURN_THRESHOLD, TURN_FIRST_THRESHOLD;
//     getInput("no_turn_threshold", NO_TURN_THRESHOLD);
//     getInput("turn_first_threshold", TURN_FIRST_THRESHOLD);

//     log(format("ballX: %.1f ballY: %.1f ballYaw: %.1f",
//                brain->data->ball.posToRobot.x,
//                brain->data->ball.posToRobot.y,
//                brain->data->ball.yawToRobot));

//     // -------- State --------
//     double vx = 0, vy = 0, vtheta = 0;
//     double kickDir  = brain->data->kickDir;
//     double dir_rb_f = brain->data->robotBallAngleToField; 
//     double deltaDir = toPInPI(kickDir - dir_rb_f);
//     double ballRange = brain->data->ball.range;
//     double ballYaw   = brain->data->ball.yawToRobot;

//     double R = ballRange; 
//     double r = range;
//     double sr = cap(R - r, 0.5, 0);  // inward-only radial bias
//     log(format("R: %.2f, r: %.2f, sr: %.2f", R, r, sr));
//     log(format("deltaDir = %.1f", deltaDir));

//     // -------- CHANGED: Error-based tangential speed --------
//     const double ST_MAX = st_far;
//     const double ST_MIN = st_near;
//     double align_err = std::min(1.0, std::fabs(deltaDir) * std::max(0.3, 1.0 / std::max(0.15, R)));
//     double st = ST_MIN + (ST_MAX - ST_MIN) * align_err;
//     if (std::fabs(deltaDir) * R < NEAR_THRESHOLD) {
//         st = std::max(st, ST_MIN);
//         log("use near speed (soft gate)");
//     }

//     // -------- Compose velocities in robot frame --------
//     double theta_robot_f = brain->data->robotPoseToField.theta; 
//     double thetat_r = dir_rb_f + M_PI / 2 * (deltaDir > 0 ? -1.0 : 1.0) - theta_robot_f; 
//     double thetar_r = dir_rb_f - theta_robot_f; 

//     vx = st * std::cos(thetat_r) + sr * std::cos(thetar_r); 
//     vy = st * std::sin(thetat_r) + sr * std::sin(thetar_r); 

//     // Rotation toward ball bearing
//     vtheta  = ballYaw * vtheta_factor; 
//     if (std::fabs(ballYaw) < NO_TURN_THRESHOLD) vtheta = 0.0;

//     // -------- CHANGED: rarer rotate-first freeze --------
//     bool need_rotate_first =
//         (std::fabs(ballYaw) > TURN_FIRST_THRESHOLD) &&
//         (std::fabs(deltaDir) < M_PI / 6) &&
//         (ballRange > r + 0.30);

//     if (need_rotate_first) {
//         vx = 0;
//         vy = 0;
//     }

//     // ============================================================
//     // CHANGE: Derive the "front/behind" and "near/side" gates
//     // ------------------------------------------------------------
//     // x_rb is the projection of (robot->ball) on kick axis: ball_x - robot_x
//     const double x_rb = R * std::cos(deltaDir);
//     const bool   IS_FRONT = (x_rb >= 0.0);
//     const bool   IS_BEHIND = !IS_FRONT;
//     // "near" gate as in your note (keep current CRAB_EXTRA band)
//     const double CRAB_EXTRA     = 0.20;
//     const bool   IS_NEAR_RADIUS = (ballRange < range + CRAB_EXTRA);
//     // "side >= 30deg" gate using TURN_FIRST_THRESHOLD (your 30°)
//     const double CRAB_YAW_FAST  = TURN_FIRST_THRESHOLD;
//     const bool   IS_SIDE_30 = (std::fabs(ballYaw) > CRAB_YAW_FAST);
//     // Kick-axis angle in robot frame, for backing up along -X_kick
//     const double theta_kick_r = kickDir - theta_robot_f;

//     log(format("gates: x_rb=%.2f front=%d behind=%d near=%d side30=%d",
//                x_rb, (int)IS_FRONT, (int)IS_BEHIND, (int)IS_NEAR_RADIUS, (int)IS_SIDE_30));
//     // ============================================================

//     // ============================================================
//     // CHANGE: Priority 1 — "Behind → go back until x_rb >= 0.5"
//     // ------------------------------------------------------------
//     // If the ball is behind along kick axis, force a back-up along -X_kick
//     // until we are at least 0.5 m behind the ball on that axis.
//     if (x_rb < -0.5) {                    // keep backing until 0.5 m behind
//     const double back_spd = std::max(0.35, st_near);
//     vx = -back_spd * std::cos(theta_kick_r);
//     vy = -back_spd * std::sin(theta_kick_r);
//     log("mode: BACKUP (ball behind >=0.5)");
//     }
//     else {
//     // ============================================================
//     // CHANGE: Priority 2 — "In penalty area + aligned with goal + ball front → shoot straight"
//     // ------------------------------------------------------------
//     // When robot enters penalty area, is aligned with goal (within goal width D=2.6m),
//     // and ball is in front, skip crabwalk and go straight to shoot.
//     auto fd = brain->config->fieldDimensions;
//     auto robotPose = brain->data->robotPoseToField;
//     const double PENALTY_AREA_START_X = fd.length / 2.0 - fd.penaltyAreaLength;
//     const double GOAL_WIDTH_HALF = fd.goalWidth / 2.0;  // D/2 = 2.6/2 = 1.3m
//     const bool IN_PENALTY_AREA = (robotPose.x >= PENALTY_AREA_START_X && robotPose.x <= fd.length / 2.0);
//     const bool ALIGNED_WITH_GOAL = (std::fabs(robotPose.y) <= GOAL_WIDTH_HALF);
//     const bool BALL_IN_FRONT = (brain->data->ball.posToRobot.x > 0);
    
//     bool skip_crabwalk_for_penalty = (IN_PENALTY_AREA && ALIGNED_WITH_GOAL && BALL_IN_FRONT);
    
//     if (skip_crabwalk_for_penalty) {
//         // Skip crabwalk, use NORMAL mode (already computed velocities above)
//         log(format("mode: PENALTY_STRAIGHT (penalty=%d aligned=%d front=%d)", 
//                    (int)IN_PENALTY_AREA, (int)ALIGNED_WITH_GOAL, (int)BALL_IN_FRONT));
//     }
//     // ============================================================
//     // CHANGE: Priority 3 — Crabwalk only when Near AND Side AND Front (but NOT in penalty area)
//     // ------------------------------------------------------------
//     // This prevents over-crabwalking and stops side-shuffling that can nudge
//     // the ball toward our own goal when we're not yet behind it.
//     else if (!need_rotate_first && IS_FRONT && IS_NEAR_RADIUS && IS_SIDE_30)
//     {
//         const double VY_BASE        = std::max(0.35, st_near);
//         const double VY_GAIN        = 1.2;
//         const double VX_KEEP        = 0.25;

//         vtheta = 0.0; // keep body fixed while shuffling
//         double vy_cmd = (ballYaw > 0 ? 1.0 : -1.0) * (VY_BASE + VY_GAIN * std::fabs(ballYaw));
//         vy = cap(vy_cmd, vyLimit, -vyLimit);

//         double vx_bias = std::max(0.15, std::min(VX_KEEP, sr));
//         vx = cap(vx_bias, vxLimit, 0.0);

//         log("mode: CRABWALK (near + side + front)"); // CHANGE: log mode
//     }
//     else {
//         // Otherwise we stay in NORMAL ADJUST (already computed above)
//         log("mode: NORMAL"); // CHANGE: log mode
//     }
//     } // end of else block for Priority 1 (BACKUP)
//     // ============================================================

//     // -------- Caps --------
//     vx     = cap(vx,     vxLimit,  -vxLimit);
//     vy     = cap(vy,     vyLimit,  -vyLimit);
//     vtheta = cap(vtheta, vthetaLimit, -vthetaLimit);

//     // -------- OPTIONAL: Slew limits --------
//     static double last_vx = 0, last_vy = 0, last_vtheta = 0;
//     auto slew = [](double target, double prev, double max_step) {
//         double dv = target - prev;
//         if (dv >  max_step) return prev + max_step;
//         if (dv < -max_step) return prev - max_step;
//         return target;
//     };
//     const double MAX_DVX  = 0.20;  // m/s per tick
//     const double MAX_DVY  = 0.30;  // m/s per tick
//     const double MAX_DVTH = 0.60;  // rad/s per tick
//     vx     = slew(vx,     last_vx,     MAX_DVX);
//     vy     = slew(vy,     last_vy,     MAX_DVY);
//     vtheta = slew(vtheta, last_vtheta, MAX_DVTH);
//     last_vx = vx; last_vy = vy; last_vtheta = vtheta;

//     // -------- Send --------
//     log(format("vx: %.1f vy: %.1f vtheta: %.1f", vx, vy, vtheta));
//     brain->client->setVelocity(vx, vy, vtheta);
//     return NodeStatus::SUCCESS;
// }



namespace {

bool isKickRayBlocked(Brain *brain, double dir, double clearance)
{
    auto ball = brain->data->ball.posToField;
    auto fd = brain->config->fieldDimensions;
    const double maxDist = fd.length;
    const double ca = cos(dir);
    const double sa = sin(dir);

    for (auto &obj : brain->data->getRobots()) {
        double dx = obj.posToField.x - ball.x;
        double dy = obj.posToField.y - ball.y;
        double along = dx * ca + dy * sa;
        if (along < 0.0 || along > maxDist) continue;

        double lateral = fabs(-sa * dx + ca * dy);
        if (lateral < clearance) return true;
    }

    return false;
}

double bestOpenPathTowardOpponentGoal(Brain *brain, double clearance)
{
    auto fd = brain->config->fieldDimensions;
    auto ball = brain->data->ball.posToField;
    const double targetX = fd.length / 2.0 + clearance;
    const double yMin = -fd.width / 2.0 + clearance;
    const double yMax = fd.width / 2.0 - clearance;
    const double laneStep = max(clearance, fd.goalWidth / 4.0);

    for (double offset = 0.0; offset <= fd.width / 2.0; offset += laneStep) {
        for (double sign : {1.0, -1.0}) {
            double targetY = sign * offset;
            if (targetY < yMin || targetY > yMax) continue;

            double dir = atan2(targetY - ball.y, targetX - ball.x);
            if (cos(dir) <= 0.0) continue;

            if (!isKickRayBlocked(brain, dir, clearance)) {
                return dir;
            }
        }
    }

    return atan2(-ball.y, targetX - ball.x);
}

double cornerKickToOpponentBox(Brain *brain)
{
    auto fd = brain->config->fieldDimensions;
    auto ball = brain->data->ball.posToField;
    const double boxCenterX = fd.length / 2.0 - fd.penaltyAreaLength / 2.0;
    const double boxCenterY = 0.0;
    return atan2(boxCenterY - ball.y, boxCenterX - ball.x);
}

bool computeSetPieceKickDir(Brain *brain, double clearance, double &dirOut)
{
    bool ballReliable = brain->tree->getEntry<bool>("ball_location_known")
        || brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    if (!ballReliable) return false;

    string realState = brain->data->realGameSubState;
    bool ourKickoff = brain->data->isKickingOff
        && brain->tree->getEntry<bool>("gc_is_kickoff_side");
    bool ourSetPiece = brain->tree->getEntry<string>("gc_game_sub_state_type") == "FREE_KICK"
        && brain->tree->getEntry<bool>("gc_is_sub_state_kickoff_side");

    if (!ourKickoff && !ourSetPiece) return false;

    if (realState == "CORNER_KICK") {
        dirOut = cornerKickToOpponentBox(brain);
        return true;
    }

    if (realState == "GOAL_KICK") {
        // Kick toward field center: straight +X with a gentle pull back to Y=0
        // when ball is off-center (factor 0.3 keeps the angle mild, ~17° max).
        auto ball = brain->data->ball.posToField;
        dirOut = atan2(-ball.y * 0.3, 1.0);
        return true;
    }

    if (realState == "PENALTY_KICK") {
        // Kick straight toward center of opponent goal.
        // Don't use the lane-scan: any slight angle causes the robot to position
        // off-axis from the penalty spot, which skews the push kick.
        auto ball = brain->data->ball.posToField;
        const double goalX = brain->config->fieldDimensions.length / 2.0;
        dirOut = atan2(-ball.y * 0.1, goalX - ball.x);
        return true;
    }

    dirOut = bestOpenPathTowardOpponentGoal(brain, clearance);
    return true;
}

NodeStatus computeKickDirPFCommon(Brain *brain, BT::TreeNode *node, rclcpp::Time &lastExecutionTime) {
    auto currentTime = brain->get_clock()->now();
    double timeSinceLastExecution = brain->msecsSince(lastExecutionTime);
    if (timeSinceLastExecution < 150.0 && lastExecutionTime.nanoseconds() != 0) {
        return NodeStatus::SUCCESS;
    }
    lastExecutionTime = currentTime;

    auto fd = brain->config->fieldDimensions;
    auto b = brain->data->ball.posToField;
    Point2D goalCenter{fd.length / 2.0, 0.0};

    double k_goal, k_tm, k_tm_face, k_op, k_edge, edgeDist, minF, satF;
    double obsClear, obsCheckDist, searchStep, searchMax, minForwardDot;
    node->getInput("goal_attract_gain", k_goal);
    node->getInput("teammate_repulse_gain", k_tm);
    node->getInput("teammate_facing_gain", k_tm_face);
    node->getInput("opponent_repulse_gain", k_op);
    node->getInput("edge_repulse_gain", k_edge);
    node->getInput("edge_influence_dist", edgeDist);
    node->getInput("obstacle_clearance", obsClear);
    node->getInput("obstacle_check_dist", obsCheckDist);
    node->getInput("search_angle_step", searchStep);
    node->getInput("search_max_angle", searchMax);
    node->getInput("min_forward_dot", minForwardDot);
    node->getInput("min_force", minF);
    node->getInput("saturate_force", satF);

    double setPieceDir;
    if (computeSetPieceKickDir(brain, obsClear, setPieceDir)) {
        brain->data->kickDir = setPieceDir;
        return NodeStatus::SUCCESS;
    }

    if (b.x > 6 && std::abs(b.y) > 1.5) {
        auto thta = atan2(-b.y, fd.length / 2.0 - b.x);
        const double sideBias = 20.0 * M_PI / 180.0;
        if (thta > 0) {
            thta += sideBias;
        } else {
            thta -= sideBias;
        }
        brain->data->kickDir = thta;
        return NodeStatus::SUCCESS;
    }

    double dxg = goalCenter.x - b.x + 1.0;
    double dyg = goalCenter.y - b.y;
    double distg = hypot(dxg, dyg) + 1e-6;
    double baseGoalDir = atan2(dyg, dxg);

    double Fx = k_goal * dxg / distg;
    double Fy = k_goal * dyg / distg;

    for (int i = 0; i < HL_MAX_NUM_PLAYERS; ++i) {
        if (i == brain->config->playerId - 1) continue;
        auto &tm = brain->data->tmStatus[i];
        if (!tm.isAlive) continue;
        double dx = tm.robotPoseToField.x - b.x;
        double dy = tm.robotPoseToField.y - b.y;
        double d2 = dx * dx + dy * dy;
        if (d2 < 1e-4) continue;
        double inv = 1.0 / d2;
        double headingToBall = atan2(b.y - tm.robotPoseToField.y, b.x - tm.robotPoseToField.x);
        double deltaHeading = fabs(toPInPI(headingToBall - tm.robotPoseToField.theta));
        double facingScore = 0.5 * (1.0 + cos(deltaHeading));
        double gain = k_tm * (1.0 + k_tm_face * facingScore);
        Fx -= gain * dx * inv;
        Fy -= gain * dy * inv;
    }

    auto obstacles = brain->data->getRobots();
    for (auto &opObj : obstacles) {
        double dx = opObj.posToField.x - b.x;
        double dy = opObj.posToField.y - b.y;
        double d2 = dx * dx + dy * dy;
        if (d2 < 1e-4) continue;
        double inv = 1.0 / d2;
        Fx -= k_op * dx * inv;
        Fy -= k_op * dy * inv;
    }

    auto applyEdge = [&](double distEdge, double nx, double ny) {
        if (distEdge < edgeDist) {
            double scale = k_edge * (1.0 / (distEdge + 1e-6) - 1.0 / edgeDist) / (distEdge + 1e-6);
            Fx += scale * nx;
            Fy += scale * ny;
        }
    };
    applyEdge(b.x - (-fd.length / 2.0), 1.0, 0.0);
    applyEdge(fd.length / 2.0 - b.x, -1.0, 0.0);
    applyEdge(b.y - (-fd.width / 2.0), 0.0, 1.0);
    applyEdge(fd.width / 2.0 - b.y, 0.0, -1.0);

    double Fnorm = hypot(Fx, Fy);
    double rawDir;
    if (Fnorm < minF) {
        rawDir = baseGoalDir;
    } else {
        if (Fnorm > satF) {
            Fx *= satF / Fnorm;
            Fy *= satF / Fnorm;
        }
        rawDir = atan2(Fy, Fx);
    }

    double forwardDot = cos(rawDir - baseGoalDir);
    if (forwardDot < minForwardDot) {
        rawDir = baseGoalDir;
    }

    auto isBlocked = [&](double ang) {
        double ca = cos(ang), sa = sin(ang);
        for (auto &opObj : obstacles) {
            double dx = opObj.posToField.x - b.x;
            double dy = opObj.posToField.y - b.y;
            double proj = dx * ca + dy * sa;
            if (proj < 0 || proj > obsCheckDist) continue;
            double lat = fabs(-sa * dx + ca * dy);
            if (lat < obsClear) return true;
        }
        return false;
    };

    if (isBlocked(rawDir)) {
        bool found = false;
        for (double a = searchStep; a <= searchMax; a += searchStep) {
            double cand1 = rawDir + a;
            double cand2 = rawDir - a;
            double candidates[2] = {cand1, cand2};
            for (double cand : candidates) {
                if (cos(cand - baseGoalDir) < minForwardDot) continue;
                if (!isBlocked(cand)) {
                    rawDir = cand;
                    found = true;
                    break;
                }
            }
            if (found) break;
        }
        if (!found) {
            rawDir = baseGoalDir;
        }
    }

    brain->data->kickDir = rawDir;
    return NodeStatus::SUCCESS;
}
}

NodeStatus CalcKickDir::tick()
{
    static rclcpp::Time lastExecutionTime;
    return computeKickDirPFCommon(brain, this, lastExecutionTime);
}

NodeStatus CalcPassTarget::tick()
{
    double minBallX, maxBallX, hasBallRange, pressureRadius, laneClearance, targetClearance, sideMargin;
    double minPassDist, maxPassDist, speedMin, speedMax;
    int minOpponents;
    getInput("min_ball_x", minBallX);
    getInput("max_ball_x", maxBallX);
    getInput("has_ball_range", hasBallRange);
    getInput("min_opponents", minOpponents);
    getInput("pressure_radius", pressureRadius);
    getInput("lane_clearance", laneClearance);
    getInput("target_clearance", targetClearance);
    getInput("side_margin", sideMargin);
    getInput("min_pass_dist", minPassDist);
    getInput("max_pass_dist", maxPassDist);
    getInput("speed_min", speedMin);
    getInput("speed_max", speedMax);

    const bool ballKnown = brain->tree->getEntry<bool>("ball_location_known")
        || brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    const auto ball = brain->data->ball.posToField;

    if (
        !ballKnown
        || !brain->data->tmImLead
        || brain->data->ball.range > hasBallRange
        || ball.x < minBallX
        || ball.x > maxBallX
    ) {
        clearOutgoingPass(brain, "conditions_not_met");
        return NodeStatus::SUCCESS;
    }

    const int pressureCount = countPressureRobotsNearBall(brain, pressureRadius);
    if (pressureCount < minOpponents) {
        clearOutgoingPass(brain, "not_enough_pressure");
        return NodeStatus::SUCCESS;
    }

    const int receiverId = choosePassReceiverId(brain);
    if (receiverId < 1) {
        clearOutgoingPass(brain, "no_receiver");
        return NodeStatus::SUCCESS;
    }

    const auto fd = brain->config->fieldDimensions;
    const auto robots = brain->data->getRobots();
    const auto receiverPose = brain->data->tmStatus[receiverId - 1].robotPoseToField;

    bool foundTarget = false;
    Point2D bestTarget{0.0, 0.0};
    double bestScore = -std::numeric_limits<double>::infinity();
    const double xMargin = 0.6;
    const double yMargin = max(0.6, sideMargin);
    const double xStep = 0.5;
    const double yStep = 0.5;
    const double minTargetX = max(ball.x + minPassDist, -fd.length / 2.0 + xMargin);
    const double maxTargetX = min(ball.x + maxPassDist, fd.length / 2.0 - xMargin);
    const double targetHalfWidth = max(0.0, fd.width / 2.0 - yMargin);
    const double minTargetY = -targetHalfWidth;
    const double maxTargetY = targetHalfWidth;

    for (double tx = minTargetX; tx <= maxTargetX; tx += xStep) {
        for (double ty = minTargetY; ty <= maxTargetY; ty += yStep) {
            Point2D target{tx, ty};
            const double passDist = norm(target.x - ball.x, target.y - ball.y);
            if (passDist < minPassDist || passDist > maxPassDist) continue;
            if (target.x <= ball.x + 0.25) continue;
            if (!passLaneIsClear(robots, ball, target, laneClearance, targetClearance)) continue;

            double minRobotDist = 10.0;
            for (const auto &robot : robots) {
                minRobotDist = min(minRobotDist, norm(robot.posToField.x - target.x, robot.posToField.y - target.y));
            }

            const double receiverDist = norm(receiverPose.x - target.x, receiverPose.y - target.y);
            const double forwardReward = target.x - ball.x;
            const double centerPenalty = fabs(target.y) * 0.1;
            const double score = minRobotDist * 2.0 + forwardReward * 0.7 - receiverDist * 0.25 - passDist * 0.05 - centerPenalty;

            if (score > bestScore) {
                bestScore = score;
                bestTarget = target;
                foundTarget = true;
            }
        }
    }

    if (!foundTarget) {
        clearOutgoingPass(brain, "no_clear_central_target");
        return NodeStatus::SUCCESS;
    }

    const double passDir = atan2(bestTarget.y - ball.y, bestTarget.x - ball.x);
    const double receiverTheta = atan2(ball.y - bestTarget.y, ball.x - bestTarget.x);
    const double speedLimit = calcPassSpeed(ball, bestTarget, speedMin, speedMax);

    const bool wasActive = brain->tree->getEntry<bool>("pass_active");
    const int oldReceiverId = brain->tree->getEntry<int>("pass_receiver_id");
    const double oldX = brain->tree->getEntry<double>("pass_target_x");
    const double oldY = brain->tree->getEntry<double>("pass_target_y");
    const bool passChanged = !wasActive || oldReceiverId != receiverId || norm(oldX - bestTarget.x, oldY - bestTarget.y) > 0.25;
    if (passChanged) {
        brain->tree->setEntry<int>("pass_seq", brain->tree->getEntry<int>("pass_seq") + 1);
    }

    brain->data->kickDir = passDir;
    brain->tree->setEntry<bool>("pass_active", true);
    brain->tree->setEntry<int>("pass_receiver_id", receiverId);
    brain->tree->setEntry<double>("pass_target_x", bestTarget.x);
    brain->tree->setEntry<double>("pass_target_y", bestTarget.y);
    brain->tree->setEntry<double>("pass_target_theta", receiverTheta);
    brain->tree->setEntry<double>("pass_speed_limit", speedLimit);

    const string passPlanMsg = format(
        "PASS_ACTIVE receiver=%d target=(%.2f, %.2f) speed=%.2f pressure=%d score=%.2f side_margin=%.2f y_bounds=(%.2f, %.2f)",
        receiverId, bestTarget.x, bestTarget.y, speedLimit, pressureCount, bestScore, yMargin, minTargetY, maxTargetY
    );
    brain->log->setTimeNow();
    brain->log->log("debug/pass_plan", rerun::TextLog(passPlanMsg));

    if (passChanged) {
        prtDebug(passPlanMsg, CYAN_CODE);
        const string passActivatedMsg = format(
            "PASS ACTIVATED receiver=%d target=(%.2f, %.2f) speed=%.2f pressure=%d",
            receiverId, bestTarget.x, bestTarget.y, speedLimit, pressureCount
        );
        prtDebug(passActivatedMsg, GREEN_CODE);

        brain->log->logToScreen(
            "tree/Pass",
            passActivatedMsg,
            0x00AAFFFF
        );
        brain->speak("pass activated", true);
    }

    return NodeStatus::SUCCESS;
}


// NodeStatus StrikerDecide::tick()
// {
//     double chaseRangeThreshold;
//     getInput("chase_threshold", chaseRangeThreshold);

//     std::string lastDecision, position;
//     getInput("decision_in", lastDecision);
//     getInput("position", position);

//     const double  kickDir   = brain->data->kickDir;
//     const double  dir_rb_f  = brain->data->robotBallAngleToField;
//     const auto    ball      = brain->data->ball;
//     const double  ballRange = ball.range;
//     const double  ballYaw   = ball.yawToRobot;

//     // original “good to kick” window
//     const double goalpostMargin = 0.3;
//     double variablemargins = 0.3;
//     bool angleGoodForKick = (dir_rb_f < kickDir + variablemargins && dir_rb_f > kickDir - variablemargins);
//     if (ball.posToRobot.x > 6 && std::fabs(ball.posToRobot.y) > 1.5) {
//         angleGoodForKick = brain->isAngleGood(goalpostMargin, "kick");
//     }

//     // Rank all strikers by cost (range + angle term), same pattern as original 2-way logic
//     struct SRank { int id; double cost; };
//     std::vector<SRank> ranks; ranks.reserve(HL_MAX_NUM_PLAYERS);

//     auto costOf = [&](double range, double thetaRb, double kdir) {
//         const double kcost = 1.5;
//         double thetaCost = std::abs(thetaRb - kdir);
//         return range + thetaCost * kcost;
//     };

//     // self
//     {
//         int self = brain->config->playerId - 1;
//         ranks.push_back({ self, costOf(ballRange, dir_rb_f, kickDir) });
//     }
//     // teammates
//     for (int i = 0; i < HL_MAX_NUM_PLAYERS; ++i) {
//         if (i == brain->config->playerId - 1) continue;
//         const auto st = brain->data->tmStatus[i];
//         const bool notPenalized = (brain->data->penalty[i] == PENALTY_NONE);
//         if (!notPenalized || !st.isAlive || st.role != "striker") continue;
//         double c = costOf(st.ballRange, st.thetaRb, st.kickDir);
//         ranks.push_back({ i, c });
//     }

//     if (!ranks.empty()) {
//         std::sort(ranks.begin(), ranks.end(),
//                   [](const SRank& a, const SRank& b){ return a.cost < b.cost; });
//     }

//     int attacker_id = -1, shadow_id = -1;
//     if (!ranks.empty()) {
//         attacker_id = ranks[0].id;
//         if (ranks.size() >= 2) shadow_id = ranks[1].id;
//     }
//     brain->tree->setEntry<int>("attacker_id", attacker_id);
//     brain->tree->setEntry<int>("shadow_id",   shadow_id);

//     const int selfIdx = brain->config->playerId - 1;
//     const bool iAmAttacker = (selfIdx == attacker_id);
//     const bool iAmShadow   = (selfIdx == shadow_id);
//     const bool iAmSupport  = (!iAmAttacker && !iAmShadow);

//     // original obstacle-avoid during kick
//     bool avoidPushing;
//     double kickAoSafeDist;
//     brain->get_parameter("obstacle_avoidance.avoid_during_kick", avoidPushing);
//     brain->get_parameter("obstacle_avoidance.kick_ao_safe_dist", kickAoSafeDist);
//     bool avoidKick = avoidPushing
//         && brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 - brain->config->fieldDimensions.goalAreaLength
//         && brain->distToObstacle(brain->data->ball.yawToRobot) < kickAoSafeDist;

//     // original “reached kick dir” helper
//     static rclcpp::Time timeLastTick = rclcpp::Time(0,0,RCL_ROS_TIME);
//     static double lastDeltaDir = 0.0;
//     double deltaDir = toPInPI(kickDir - dir_rb_f);
//     auto now = brain->get_clock()->now();
//     auto dt  = brain->msecsSince(timeLastTick);
//     bool reachedKickDir =
//         (deltaDir * lastDeltaDir <= 0 && std::fabs(deltaDir) < M_PI/6 && dt < 100) ||
//         std::fabs(deltaDir) < 0.1;
//     timeLastTick = now;
//     lastDeltaDir = deltaDir;

//     const bool iKnowBallPos      = brain->tree->getEntry<bool>("ball_location_known");
//     const bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");

//     std::string newDecision;

//     if (!(iKnowBallPos || tmBallPosReliable)) {
//         newDecision = "find";
//     }
//     else if (iAmSupport) {
//         newDecision = "retreat";       // 3rd = backstop
//     }
//     else if (iAmShadow) {
//         newDecision = "assist";        // 2nd = shadow (Assist handles geometry)
//     }
//     else { // Attacker
//         if (ballRange > chaseRangeThreshold * (lastDecision == "chase" ? 0.9 : 1.0)) {
//             newDecision = "chase";
//         }
//         else if (((angleGoodForKick && !brain->data->isFreekickKickingOff) || reachedKickDir)
//                  && brain->data->ballDetected
//                  && std::fabs(ballYaw) < M_PI/2.
//                  && !avoidKick) {
//             newDecision = (brain->data->kickType == "cross") ? "cross" : "kick";
//             brain->data->isFreekickKickingOff = false;
//         }
//         else {
//             newDecision = "adjust";
//         }
//     }

//     setOutput("decision_out", newDecision);
//     return NodeStatus::SUCCESS;
// }

NodeStatus StrikerDecide::tick() {
    auto log = [=](string msg) {
        brain->log->setTimeNow();
        brain->log->log("debug/striker_decide", rerun::TextLog(msg));
    };

    double chaseRangeThreshold;
    double kickyaw;
    getInput("chase_threshold", chaseRangeThreshold);
    string lastDecision, position;
    getInput("decision_in", lastDecision);
    getInput("position", position);
    getInput("kickyaw", kickyaw);

    double kickDir = brain->data->kickDir;
    setOutput("chase_kick_dir_override", false);
    setOutput("chase_kick_dir", kickDir);
    double dir_rb_f = brain->data->robotBallAngleToField; 
    auto ball = brain->data->ball;
    double ballRange = ball.range;
    double ballYaw = ball.yawToRobot;
    double ballX = ball.posToRobot.x;
    double ballY = ball.posToRobot.y;
    
    const double goalpostMargin = 0.3 ;
    double variablemargins = 0.4;//- 0.2 * ballX/7; 
    //bool angleGoodForKick = brain->isAngleGood(goalpostMargin, "kick");
    double _angleDiff = toPInPI(dir_rb_f - kickDir);
    bool angleGoodForKick = fabs(_angleDiff) < variablemargins;
    auto myIdx = brain->config->playerId - 1;
    // Note: removed dead shadow-variable block (ballX > 8 is unreachable in kick range)
    // Initialize from my own status (needed for lost_cost / defender_id to be valid)
    // this section determines if I am a defender or striker using cost comparison
    
    
    // =======================================================
    // Role switching using communicated attacker role.
    // Does NOT change defender behavior below.
    // =======================================================

    double kcost;
    double TAKEOVER_MARGIN;
    double TAKEOVER_CONFIRM_MSEC;
    double MIN_ROLE_HOLD_MSEC;
    double NO_VALID_ATTACKER_TIMEOUT_MSEC;
    double ROLE_COMM_TIMEOUT_MSEC;
    int initialAttackerId;

    getInput("role_kcost", kcost);
    getInput("role_takeover_margin", TAKEOVER_MARGIN);
    getInput("role_takeover_confirm_msec", TAKEOVER_CONFIRM_MSEC);
    getInput("role_min_hold_msec", MIN_ROLE_HOLD_MSEC);
    getInput("role_no_attacker_timeout_msec", NO_VALID_ATTACKER_TIMEOUT_MSEC);
    getInput("role_comm_timeout_msec", ROLE_COMM_TIMEOUT_MSEC);
    getInput("role_initial_attacker_id", initialAttackerId);

    int initialAttackerIdx = std::max(0, initialAttackerId - 1);

    auto calcAttackCost = [&](double range, double thetaRb, double kdir) {
        double angleCost = std::fabs(toPInPI(thetaRb - kdir));
        return range + angleCost * kcost;
    };

    double myCost = calcAttackCost(ballRange, dir_rb_f, kickDir);

    // Make sure communication can broadcast the current cost.
    brain->data->tmMyCost = myCost;

    int visibleAttackerIdx = -1;
    double visibleAttackerCost = std::numeric_limits<double>::infinity();

    for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
        if (i == myIdx) continue;

        auto status = brain->data->tmStatus[i];

        double commAgeMsec = brain->msecsSince(status.timeLastCom);

        bool validTeammate =
            commAgeMsec < ROLE_COMM_TIMEOUT_MSEC &&
            status.isAlive &&
            status.role == "striker" &&
            brain->data->penalty[i] == PENALTY_NONE;

        if (!validTeammate) continue;

        // Only treat teammate as attacker if he explicitly communicates isLead=true.
        if (!status.isLead) continue;

        double teammateCost = calcAttackCost(
            status.ballRange,
            status.thetaRb,
            status.kickDir
        );

        // If more than one teammate claims lead, use the best-cost one as the visible attacker.
        if (teammateCost < visibleAttackerCost) {
            visibleAttackerCost = teammateCost;
            visibleAttackerIdx = i;
        }
    }

    auto roleNow = brain->get_clock()->now();

    if (!_roleInitialized) {
        _roleInitialized = true;

        // Startup only. This does not force future switching by ID.
        _iAmAttacker = (myIdx == initialAttackerIdx);

        _lastRoleChangeTime = roleNow;
    }

    bool holdExpired =
        brain->msecsSince(_lastRoleChangeTime) > MIN_ROLE_HOLD_MSEC;

    bool seeCommunicatedAttacker = (visibleAttackerIdx >= 0);

    // =======================================================
    // Case 1: I am currently attacker.
    // If someone else claims attacker, I immediately yield.
    // To become attacker again later, I must beat him by margin.
    // =======================================================
    if (_iAmAttacker) {

        if (seeCommunicatedAttacker) {
            _iAmAttacker = false;
            _lastRoleChangeTime = roleNow;

            _takeoverTimerActive = false;
            _noValidAttackerTimerActive = false;
        } else {
            _takeoverTimerActive = false;
            _noValidAttackerTimerActive = false;
        }
    }

    // =======================================================
    // Case 2: I am currently not attacker.
    // Become attacker only if:
    // 1. no attacker is visible for timeout, or
    // 2. I am better than visible attacker by margin for confirm time.
    // =======================================================
    else {

        if (seeCommunicatedAttacker) {
            _noValidAttackerTimerActive = false;

            bool iAmClearlyBetter =
                myCost + TAKEOVER_MARGIN < visibleAttackerCost;

            if (iAmClearlyBetter && holdExpired) {
                if (!_takeoverTimerActive || _takeoverCandidateIdx != myIdx) {
                    _takeoverTimerActive = true;
                    _takeoverCandidateIdx = myIdx;
                    _takeoverSince = roleNow;
                }

                bool takeoverConfirmed =
                    brain->msecsSince(_takeoverSince) > TAKEOVER_CONFIRM_MSEC;

                if (takeoverConfirmed) {
                    _iAmAttacker = true;
                    _lastRoleChangeTime = roleNow;
                    _takeoverTimerActive = false;
                }
            } else {
                _takeoverTimerActive = false;
            }
        } else {
            // No communicated attacker visible.
            // Do not attack immediately; wait for timeout.
            if (!_noValidAttackerTimerActive) {
                _noValidAttackerTimerActive = true;
                _noValidAttackerSince = roleNow;
            }

            bool attackerMissingTooLong =
                brain->msecsSince(_noValidAttackerSince) > NO_VALID_ATTACKER_TIMEOUT_MSEC;

            if (attackerMissingTooLong && holdExpired) {
                _iAmAttacker = true;
                _lastRoleChangeTime = roleNow;
                _noValidAttackerTimerActive = false;
                _takeoverTimerActive = false;
            }
        }
    }

    // This is the only value used by your existing decision logic below.
    bool defender = !_iAmAttacker;

    // Publish role for communication/debugging.
    brain->tree->setEntry<bool>("is_lead", _iAmAttacker);
    brain->tree->setEntry<bool>("is_defender", defender);
    brain->tree->setEntry<int>("attacker_id", _iAmAttacker ? myIdx : visibleAttackerIdx);

    // Also update old communication variables, because your communication currently sends tmImLead.
    brain->data->tmImLead = _iAmAttacker;

    log(format(
        "role comm | myIdx=%d attacker=%d defender=%d myCost=%.2f visibleAttacker=%d visibleAttackerCost=%.2f",
        myIdx,
        (int)_iAmAttacker,
        (int)defender,
        myCost,
        visibleAttackerIdx,
        visibleAttackerCost
    ));

    // =======================================================
    // 5v5 multi-role assignment (lead / support / defender_close / defender_far).
    // GATED on numOfPlayers >= 4. With numOfPlayers == 3 we keep the original
    // 3v3 lead/defender split and the legacy retreat/DefenceChase decision
    // routing — byte-identical behaviour to the pre-5v5 code.
    //
    // The lead/non-lead split is already decided above by the hysteresis. Among
    // non-leads we cost-sort to pick support and the two defenders. With only
    // one non-lead alive (4-robot fallback => 3 strikers), the single defender
    // does the K1-style cross-field y-keep.
    // =======================================================
    const bool useMultiRoles = (brain->config->numOfPlayers >= 4);

    int leadStrikerIdx     = _iAmAttacker ? myIdx : visibleAttackerIdx;
    int supportStrikerIdx  = -1;
    int defenderCloseIdx   = -1;
    int defenderFarIdx     = -1;
    int singleDefenderIdx  = -1;
    std::string myStrikerRole = _iAmAttacker ? "lead" : "";

    if (useMultiRoles) {
        struct StrikerCost { int idx; double cost; };
        std::vector<StrikerCost> nonLeadCosts;

        auto addNonLead = [&](int idx, double cost) {
            if (idx == leadStrikerIdx) return;
            nonLeadCosts.push_back({idx, cost});
        };

        addNonLead(myIdx, myCost);
        for (int i = 0; i < HL_MAX_NUM_PLAYERS; ++i) {
            if (i == myIdx) continue;
            const auto &status = brain->data->tmStatus[i];
            const double commAge = brain->msecsSince(status.timeLastCom);
            if (!status.isAlive) continue;
            if (status.role != "striker") continue;
            if (brain->data->penalty[i] != PENALTY_NONE) continue;
            if (commAge >= ROLE_COMM_TIMEOUT_MSEC) continue;
            double cost = status.ballRange + std::fabs(toPInPI(status.thetaRb - status.kickDir)) * kcost;
            addNonLead(i, cost);
        }
        std::sort(nonLeadCosts.begin(), nonLeadCosts.end(),
                  [](const StrikerCost &a, const StrikerCost &b) { return a.cost < b.cost; });

        if (nonLeadCosts.size() == 1) {
            singleDefenderIdx = nonLeadCosts[0].idx;
        } else if (nonLeadCosts.size() == 2) {
            // 4-robot live-count fallback: one lead + one support + one defender
            supportStrikerIdx = nonLeadCosts[0].idx;
            singleDefenderIdx = nonLeadCosts[1].idx;
        } else if (nonLeadCosts.size() >= 3) {
            supportStrikerIdx = nonLeadCosts[0].idx;

            // Suffocate defender swap: the two bottom-cost non-leads are the
            // defenders, but who is close vs far is fixed by player ID (lower
            // = close). This stops the two defenders from swapping imaginary
            // goals every tick when the ball wiggles and their costs flicker.
            // They only stop being defenders if one of them moves OUT of the
            // bottom 2 entirely (i.e., becomes support or lead via hysteresis).
            int d1 = nonLeadCosts[1].idx;
            int d2 = nonLeadCosts[2].idx;
            if (d1 < d2) {
                defenderCloseIdx = d1;
                defenderFarIdx   = d2;
            } else {
                defenderCloseIdx = d2;
                defenderFarIdx   = d1;
            }
        }

        if (!_iAmAttacker) {
            if (myIdx == supportStrikerIdx)      myStrikerRole = "support";
            else if (myIdx == defenderCloseIdx)  myStrikerRole = "defender_close";
            else if (myIdx == defenderFarIdx)    myStrikerRole = "defender_far";
            else if (myIdx == singleDefenderIdx) myStrikerRole = "defender";
            else                                  myStrikerRole = "defender"; // safety net
        }
    }

    brain->tree->setEntry<int>("lead_striker_id",      leadStrikerIdx);
    brain->tree->setEntry<int>("support_striker_id",   supportStrikerIdx);
    brain->tree->setEntry<int>("defender_close_id",    defenderCloseIdx);
    brain->tree->setEntry<int>("defender_far_id",      defenderFarIdx);
    brain->tree->setEntry<int>("single_defender_id",   singleDefenderIdx);
    brain->tree->setEntry<std::string>("my_striker_role", myStrikerRole);

    log(format(
        "5v5 roles | multi=%d me=%d role=%s lead=%d support=%d def_close=%d def_far=%d single_def=%d",
        (int)useMultiRoles, myIdx, myStrikerRole.c_str(),
        leadStrikerIdx, supportStrikerIdx, defenderCloseIdx, defenderFarIdx, singleDefenderIdx
    ));

    // ---- Configurable 5v5 defender engagement, computed fresh every tick. ----
    const bool isDefenderClose = myStrikerRole == "defender_close";
    const bool isDefenderFar = myStrikerRole == "defender_far";
    const bool bothDefendersChase =
        brain->config->defenderCloseChase
        && brain->config->defenderFarChase;
    const bool roleChaseEnabled =
        (isDefenderClose && brain->config->defenderCloseChase)
        || (isDefenderFar && brain->config->defenderFarChase);

    bool ownsBallSide = true;
    if (bothDefendersChase) {
        const bool ballInCenterStrip =
            std::fabs(ball.posToField.y) <= brain->config->fieldDimensions.circleRadius;
        if (ballInCenterStrip) {
            // Match DefenderPosition's fixed split: close owns +Y, far owns -Y.
            ownsBallSide =
                (isDefenderClose && ball.posToField.y >= 0.0)
                || (isDefenderFar && ball.posToField.y < 0.0);
        } else {
            // Both defenders shift toward the ball outside the strip. The close
            // defender is the outer 2x arm, so it owns the engagement.
            ownsBallSide = isDefenderClose;
        }
    }

    const bool defenderEngageEligible =
        useMultiRoles
        && (ball.posToField.x < 0.0)
        && roleChaseEnabled
        && ownsBallSide
        && ballRange <= brain->config->defenderChaseMaxRange;
    const double effectiveChaseThreshold =
        chaseRangeThreshold * (lastDecision == "chase" ? 0.9 : 1.0);
    const bool defenderActivelyChasing =
        defenderEngageEligible
        && ballRange > effectiveChaseThreshold;

    if (defenderActivelyChasing) {
        // Preserve the existing away-from-own-goal chase approach without
        // overwriting BrainData::kickDir. Once close, the shared adjust/kick
        // path sees the exact scoring/pass direction used by the lead striker.
        double awayKickDir = atan2(
            ball.posToField.y,
            ball.posToField.x + brain->config->fieldDimensions.length / 2.0
        );
        setOutput("chase_kick_dir_override", true);
        setOutput("chase_kick_dir", awayKickDir);
        kickDir = awayKickDir;
        angleGoodForKick = (dir_rb_f < kickDir + variablemargins && dir_rb_f > kickDir - variablemargins);
    }

    bool avoidPushing;
    double kickAoSafeDist;
    brain->get_parameter("obstacle_avoidance.avoid_during_kick", avoidPushing);
    brain->get_parameter("obstacle_avoidance.kick_ao_safe_dist", kickAoSafeDist);
    bool avoidKick = avoidPushing 
        && brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 - brain->config->fieldDimensions.goalAreaLength
        && brain->distToObstacle(brain->data->ball.yawToRobot) < kickAoSafeDist;

    log(format("ballRange: %.2f, ballYaw: %.2f, ballX:%.2f, ballY: %.2f kickDir: %.2f, dir_rb_f: %.2f, angleGoodForKick: %d",
        ballRange, ballYaw, ballX, ballY, kickDir, dir_rb_f, angleGoodForKick));

    
    double deltaDir = toPInPI(kickDir - dir_rb_f);
    auto now = brain->get_clock()->now();
    auto dt = brain->msecsSince(timeLastTick);
    bool reachedKickDir = 
        deltaDir * lastDeltaDir <= 0 
        && fabs(deltaDir) < M_PI / 6
        && dt < 100;
    reachedKickDir = reachedKickDir || fabs(deltaDir) < 0.1;
    timeLastTick = now;
    lastDeltaDir = deltaDir;
    string newDecision;
    auto color = 0xFFFFFFFF; 
    bool iKnowBallPos = brain->tree->getEntry<bool>("ball_location_known");
    bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    bool incomingPass = loadIncomingPassForMe(brain);
    bool passActive = brain->tree->getEntry<bool>("pass_active");
    int passReceiverId = brain->tree->getEntry<int>("pass_receiver_id");
    double passSpeedLimit = brain->tree->getEntry<double>("pass_speed_limit");
    bool passAligned = fabs(toPInPI(kickDir - dir_rb_f)) < 0.18 || reachedKickDir;

    if (incomingPass)
    {
        newDecision = "go_long";
        color = 0xAA55FFFF;
    }
    else if (!(iKnowBallPos || tmBallPosReliable))
    {
        newDecision = "find";
        color = 0xFFFFFFFF;
    } else if (passActive && passReceiverId != brain->config->playerId) {
        if (
            passAligned
            && brain->data->ballDetected
            && fabs(brain->data->ball.yawToRobot) < M_PI / 2.
            && !avoidKick
        ) {
            newDecision = "pass";
            color = 0x00AAFFFF;
        } else {
            newDecision = "pass_adjust";
            color = 0xAA00FFFF;
        }
    }
    // ---- 5v5/4v4 multi-role routing (gated on useMultiRoles for 3v3 backward compat) ----
    else if (useMultiRoles && myStrikerRole == "support") {
        newDecision = "supporting";
        color = 0xFF00FFFF;
    }
    else if (useMultiRoles
             && (myStrikerRole == "defender_close" || myStrikerRole == "defender_far"
                 || myStrikerRole == "defender")
             && !defenderEngageEligible)
    {
        // Hold the imaginary-goal mirror position (4-robot fallback defender does cross-field y-keep).
        newDecision = "defend_pos";
        color = 0x00FFFFFF;
    }
    // Original 3v3 retreat behaviour. The multi-role defenders above never route
    // through DefenceChase.
    else if (!useMultiRoles && defender && ball.posToField.x > -3.5) {
        newDecision = "retreat";
        color = 0x00FFFFFF;
    }
    else if (ballRange > chaseRangeThreshold * (lastDecision == "chase" ? 0.9 : 1.0))
    {
        newDecision = "chase";
        color = 0x0000FFFF;
    } else if (
        (
            (angleGoodForKick && !brain->data->isFreekickKickingOff) 
            || reachedKickDir
        )
        && brain->data->ballDetected
        && fabs(brain->data->ball.yawToRobot) < M_PI / 2.
        && !avoidKick
        //&& ball.range < 1.5
    ) {
        if (brain->data->kickType == "cross") 
        {
            newDecision = "cross";
            color = 0x00FF00FF;        
            brain->data->isFreekickKickingOff = false; 
        }
            else if (fabs(brain->data->ball.yawToRobot) < kickyaw) 
        {
            newDecision = "kick"; 
            color = 0x00FF00FF;
            brain->data->isFreekickKickingOff = false; 
        }     
        else
        {
            newDecision = "adjust";
            color = 0xFFFF00FF;
        }

    }
    else
    {
        newDecision = "adjust";
        color = 0xFFFF00FF;
    }

    // NEAR_GOAL_SHOOT: open play only (no kickoff, no set piece). Ball at our
    // feet, already lined up to kick, within 1.5 m of the opponent goal ->
    // one real leg shot, at most one every 3 s. Otherwise unchanged.
    static rclcpp::Time lastShootTime;
    static bool hasShot = false;
    if ((newDecision == "kick" || newDecision == "adjust")
        && !brain->data->isKickingOff
        && brain->tree->getEntry<string>("gc_game_sub_state_type") == "NONE"
        && ballRange < 0.35) {
        const auto &fd = brain->config->fieldDimensions;
        const double distToGoal = hypot(fd.length / 2.0 - ball.posToField.x, ball.posToField.y);
        const double goalDir = atan2(-ball.posToField.y, fd.length / 2.0 - ball.posToField.x);
        const double headingErr = fabs(toPInPI(goalDir - brain->data->robotPoseToField.theta));
        const double openHalf = std::min(0.4, atan2(fd.goalWidth / 2.0 - 0.15, std::max(distToGoal, 0.3)));
        const bool facingGoal = headingErr < openHalf;
        const bool ballInFront = fabs(brain->data->ball.yawToRobot) < 0.35;
        if (distToGoal < 1.5 && facingGoal && ballInFront
            && (!hasShot || brain->msecsSince(lastShootTime) > 3000)) {
            newDecision = "shoot";
            color = 0x00FF00FF;
            lastShootTime = brain->get_clock()->now();
            hasShot = true;
        }
    }

    setOutput("decision_out", newDecision);
    const string decisionMsg = format(
        "Decision: %s ballrange: %.2f ballyaw: %.2f kickDir: %.2f rbDir: %.2f angleGoodForKick: %d lead: %d passTo: %d passSpeed: %.2f",
        newDecision.c_str(), ballRange, ballYaw, kickDir, dir_rb_f, angleGoodForKick, brain->data->tmImLead, passReceiverId, passSpeedLimit
    );
    if (newDecision != lastDecision && (isPassDecision(newDecision) || isPassDecision(lastDecision))) {
        prtDebug("PASS_DECISION " + decisionMsg, MAGENTA_CODE);
    }

    brain->log->logToScreen(
        "tree/Decide",
        decisionMsg,
        color
    );
    return NodeStatus::SUCCESS;
}

// NodeStatus StrikerDecide::tick() {
//     auto log = [=](string msg) {
//         brain->log->setTimeNow();
//         brain->log->log("debug/striker_decide", rerun::TextLog(msg));
//     };

//     double chaseRangeThreshold;
//     getInput("chase_threshold", chaseRangeThreshold);
//     string lastDecision, position;
//     getInput("decision_in", lastDecision);
//     getInput("position", position);

//     double kickDir = brain->data->kickDir;
//     double dir_rb_f = brain->data->robotBallAngleToField; 
//     auto ball = brain->data->ball;
//     double ballRange = ball.range;
//     double ballYaw = ball.yawToRobot;
//     double ballX = ball.posToRobot.x;
//     double ballY = ball.posToRobot.y;
    
//     const double goalpostMargin = 0.3 ;
//     double variablemargins = 0.4;//- 0.2 * ballX/7; 
//     //bool angleGoodForKick = brain->isAngleGood(goalpostMargin, "kick");
//     bool angleGoodForKick = (dir_rb_f < kickDir + variablemargins && dir_rb_f > kickDir - variablemargins );
//     auto myIdx = brain->config->playerId - 1;
//     //if (ballX > 6 && abs(ballY) > 1.5) {bool angleGoodForKick = brain->isAngleGood(goalpostMargin, "kick");}
//     // Initialize from my own status (needed for lost_cost / defender_id to be valid)
//     // this section determines if I am a defender or striker using cost comparison
//     int defender_id = myIdx;
//     bool defender = false; 
//     double thetaCost = abs(dir_rb_f - kickDir);
//     double kcost = 1.5;

//     for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
//         if (i == myIdx) continue; // skip myself
//         auto status = brain->data->tmStatus[i];
//         if (status.isAlive && status.role == "striker") {
//             // compare cost
//             double statusThetaCost = abs(status.thetaRb - status.kickDir);
//             if (status.ballRange + statusThetaCost * kcost <  ballRange + thetaCost * kcost) {
//                 defender = true;
//                 cout << "defender: " << defender;
//                 prtDebug("is defender is put true");
//                 break;
//             }
//             else{
//                 cout << "defender: " << defender;
//                 defender = false;
//                 prtDebug("is defender is put false");

//             }
//         } 
//     }
//     bool avoidPushing;
//     double kickAoSafeDist;
//     brain->get_parameter("obstacle_avoidance.avoid_during_kick", avoidPushing);
//     brain->get_parameter("obstacle_avoidance.kick_ao_safe_dist", kickAoSafeDist);
//     bool avoidKick = avoidPushing 
//         && brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 - brain->config->fieldDimensions.goalAreaLength
//         && brain->distToObstacle(brain->data->ball.yawToRobot) < kickAoSafeDist;

//     log(format("ballRange: %.2f, ballYaw: %.2f, ballX:%.2f, ballY: %.2f kickDir: %.2f, dir_rb_f: %.2f, angleGoodForKick: %d",
//         ballRange, ballYaw, ballX, ballY, kickDir, dir_rb_f, angleGoodForKick));

    
//     double deltaDir = toPInPI(kickDir - dir_rb_f);
//     auto now = brain->get_clock()->now();
//     auto dt = brain->msecsSince(timeLastTick);
//     bool reachedKickDir = 
//         deltaDir * lastDeltaDir <= 0 
//         && fabs(deltaDir) < M_PI / 6
//         && dt < 100;
//     reachedKickDir = reachedKickDir || fabs(deltaDir) < 0.1;
//     timeLastTick = now;
//     lastDeltaDir = deltaDir;
    
//     string newDecision;
//     auto color = 0xFFFFFFFF; 
//     bool iKnowBallPos = brain->tree->getEntry<bool>("ball_location_known");
//     bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
//     if (!(iKnowBallPos || tmBallPosReliable))
//     {
//         newDecision = "find";
//         color = 0xFFFFFFFF;
//     } else if (defender && ball.posToField.x > 0) {
//         newDecision = "retreat";
//         color = 0x00FFFFFF;
//     } else if (ballRange > chaseRangeThreshold * (lastDecision == "chase" ? 0.9 : 1.0))
//     {
//         newDecision = "chase";
//         color = 0x0000FFFF;
//     } else if (
//         (
//             (angleGoodForKick && !brain->data->isFreekickKickingOff) 
//             || reachedKickDir
//         )
//         && brain->data->ballDetected
//         && fabs(brain->data->ball.yawToRobot) < M_PI / 2.
//         && !avoidKick
//         //&& ball.range < 1.5
//     ) {
//         if (brain->data->kickType == "cross") newDecision = "cross";
//         else newDecision = "kick";      
//         color = 0x00FF00FF;
//         brain->data->isFreekickKickingOff = false; 
//     }
//     else
//     {
//         newDecision = "adjust";
//         color = 0xFFFF00FF;
//     }

//     setOutput("decision_out", newDecision);
//     brain->log->logToScreen(
//         "tree/Decide",
//         format(
//             "Decision: %s ballrange: %.2f ballyaw: %.2f kickDir: %.2f rbDir: %.2f angleGoodForKick: %d lead: %d", 
//             newDecision.c_str(), ballRange, ballYaw, kickDir, dir_rb_f, angleGoodForKick, brain->data->tmImLead
//         ),
//         color
//     );
//     return NodeStatus::SUCCESS;
// }

NodeStatus GoalieDecide::tick()
{

    double chaseRangeThreshold;
    getInput("chase_threshold", chaseRangeThreshold);
    string lastDecision, position;
    getInput("decision_in", lastDecision);

    double kickDir = atan2(brain->data->ball.posToField.y, brain->data->ball.posToField.x + brain->config->fieldDimensions.length / 2);
    double dir_rb_f = brain->data->robotBallAngleToField;
    auto goalPostAngles = brain->getGoalPostAngles(0.3);
    double theta_l = goalPostAngles[0]; 
    double theta_r = goalPostAngles[1]; 
    bool angleIsGood = (dir_rb_f > -M_PI / 2 && dir_rb_f < M_PI / 2);
    double ballRange = brain->data->ball.range;
    double ballYaw = brain->data->ball.yawToRobot;

    string newDecision;
    auto color = 0xFFFFFFFF; 
    bool iKnowBallPos = brain->tree->getEntry<bool>("ball_location_known");
    bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    if (!(iKnowBallPos || tmBallPosReliable))
    {
        newDecision = "find";
        color = 0x0000FFFF;
    }
    else if (brain->data->ball.posToField.x > 0 - static_cast<double>(lastDecision == "retreat"))
    {
        newDecision = "retreat";
        color = 0xFF00FFFF;
    } else if (ballRange > chaseRangeThreshold * (lastDecision == "chase" ? 0.9 : 1.0))
    {
        newDecision = "chase";
        color = 0x00FF00FF;
    }
    else if (angleIsGood)
    {
        newDecision = "kick";
        color = 0xFF0000FF;
    }
    else
    {
        newDecision = "adjust";
        color = 0x00FFFFFF;
    }

    setOutput("decision_out", newDecision);
    brain->log->logToScreen("tree/Decide",
                            format("Decision: %s ballrange: %.2f ballyaw: %.2f kickDir: %.2f rbDir: %.2f angleIsGood: %d", newDecision.c_str(), ballRange, ballYaw, kickDir, dir_rb_f, angleIsGood),
                            color);
    return NodeStatus::SUCCESS;
}

tuple<double, double, double> Kick::_calcSpeed() {
    double vx, vy, msecKick;


    double vxLimit, vyLimit;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    int minMSecKick;
    getInput("min_msec_kick", minMSecKick);
    double vxFactor = brain->config->vxFactor;   
    double yawOffset = brain->config->yawOffset; 


    double adjustedYaw = brain->data->ball.yawToRobot + yawOffset;
    double tx = cos(adjustedYaw) * brain->data->ball.range; 
    double ty = sin(adjustedYaw) * brain->data->ball.range;

    if (fabs(ty) < 0.01 && fabs(adjustedYaw) < 0.01)
    { 
        vx = vxLimit;
        vy = 0.0;
    }
    else
    { 
        vy = ty > 0 ? vyLimit : -vyLimit;
        vx = vy / ty * tx * vxFactor;
        if (fabs(vx) > vxLimit)
        {
            vy *= vxLimit / vx;
            vx = vxLimit;
        }
    }


    double speed = norm(vx, vy);
    msecKick = speed > 1e-5 ? minMSecKick + static_cast<int>(brain->data->ball.range / speed * 1000) : minMSecKick;
    
    return make_tuple(vx, vy, msecKick);
}

NodeStatus Kick::onStart()
{
    _minRange = brain->data->ball.range;
    _speed = 2.5;
    _startTime = brain->get_clock()->now();

    _kickSpeedLimit = getInput<double>("speed_limit").value();
    brain->tree->setEntry<bool>("pass_kick_active", true);

    bool avoidPushing;
    double kickAoSafeDist;
    brain->get_parameter("obstacle_avoidance.avoid_during_kick", avoidPushing);
    brain->get_parameter("obstacle_avoidance.kick_ao_safe_dist", kickAoSafeDist);
    string role = brain->tree->getEntry<string>("player_role");
    if (
        avoidPushing
        && (role != "goal_keeper")
        && brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 - brain->config->fieldDimensions.goalAreaLength
        && brain->distToObstacle(brain->data->ball.yawToRobot) < kickAoSafeDist
    ) {
        brain->client->setVelocity(-0.1, 0, 0);
        brain->tree->setEntry<bool>("pass_kick_active", false);
        return NodeStatus::SUCCESS;
    }

    // 发布运动指令
    double angle = brain->data->ball.yawToRobot;
    brain->client->crabWalk(angle, _speed);
    return NodeStatus::RUNNING;
}

NodeStatus Kick::onRunning()
{
    auto log = [=](string msg) {
        brain->log->setTimeNow();
        brain->log->log("debug/Kick", rerun::TextLog(msg));
    };


    bool enableAbort;
    brain->get_parameter("strategy.abort_kick_when_ball_moved", enableAbort);
    auto ballRange = brain->data->ball.range;
    const double MOVE_RANGE_THRESHOLD = 0.3;
    const double BALL_LOST_THRESHOLD = 1000;  
    if (
        enableAbort 
        && (
            (brain->data->ballDetected && ballRange - _minRange > MOVE_RANGE_THRESHOLD) 
            || brain->msecsSince(brain->data->ball.timePoint) > BALL_LOST_THRESHOLD 
        )
    ) {
        log("ball moved, abort kick");
        brain->tree->setEntry<bool>("pass_kick_active", false);
        return NodeStatus::SUCCESS;
    }


    if (ballRange < _minRange) _minRange = ballRange;    

    
    bool avoidPushing;
    brain->get_parameter("obstacle_avoidance.avoid_during_kick", avoidPushing);
    double kickAoSafeDist;
    brain->get_parameter("obstacle_avoidance.kick_ao_safe_dist", kickAoSafeDist);
    if (
        avoidPushing
        && brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 - brain->config->fieldDimensions.goalAreaLength
        && brain->distToObstacle(brain->data->ball.yawToRobot) < kickAoSafeDist
    ) {
        brain->client->setVelocity(-0.1, 0, 0);
        brain->tree->setEntry<bool>("pass_kick_active", false);
        return NodeStatus::SUCCESS;
    }


    double msecs = getInput<double>("min_msec_kick").value();
    double speed = getInput<double>("speed_limit").value();
    msecs = msecs + brain->data->ball.range / speed * 1000;
    if (brain->msecsSince(_startTime) > msecs) { 
        brain->client->setVelocity(0, 0, 0);
        _logKickTrial("completed");
        if (brain->tree->getEntry<string>("gc_game_sub_state_type") == "FREE_KICK"
            && (brain->tree->getEntry<bool>("gc_set_play_execute")
                || brain->tree->getEntry<bool>("gc_set_play_early_kick_ready"))) {
            brain->tree->setEntry<bool>("gc_set_play_kick_done", true);
        }
        brain->tree->setEntry<bool>("pass_kick_active", false);
        brain->tree->setEntry<bool>("pass_active", false);  // stop receiver from go_long after kick
        return NodeStatus::SUCCESS;
    }


    if (brain->data->ballDetected) { 
        double angle = brain->data->ball.yawToRobot;
        double speed = getInput<double>("speed_limit").value();
        _speed += 0.1; 
        speed = min(speed, _speed);
        brain->client->crabWalk(angle, speed);
    }

    return NodeStatus::RUNNING;
}

void Kick::_logKickTrial(const string &reason)
{
    double elapsed = brain->msecsSince(_startTime);
    double minMsecKick = getInput<double>("min_msec_kick").value();
    int64_t timeNs = brain->get_clock()->now().nanoseconds();

    string msg = format(
        "KICK_TRIAL | reason: %s | speed_limit: %.3f | min_msec_kick: %.0f | elapsed_ms: %.0f | time_ns: %ld "
        "(log your ball dx, dy manually against this line)",
        reason.c_str(), _kickSpeedLimit, minMsecKick, elapsed, (long)timeNs);
    prtDebug(msg);
    brain->log->setTimeNow();
    brain->log->log("experiment/kick_trial", rerun::TextLog(msg));
}

void Kick::onHalted()
{
    // Do NOT manipulate _startTime here — old -100s trick caused instant-complete on next kick.
    brain->tree->setEntry<bool>("pass_kick_active", false);
    brain->tree->setEntry<bool>("pass_active", false);  // clear pass state so receiver stops go_long
}

NodeStatus StandStill::onStart()
{

    _startTime = brain->get_clock()->now();


    brain->client->setVelocity(0, 0, 0);
    return NodeStatus::RUNNING;
}

NodeStatus StandStill::onRunning()
{
    double msecs;
    getInput("msecs", msecs);
    if (brain->msecsSince(_startTime) < msecs) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::RUNNING;
    }


    return NodeStatus::SUCCESS;
}

void StandStill::onHalted()
{
    double msecs;
    getInput("msecs", msecs);
    _startTime -= rclcpp::Duration(- 2 * msecs, 0);
}


NodeStatus RobotFindBall::onStart()
{
    auto log = [=](string msg) {
        // brain->log->setTimeNow();
        // brain->log->log("debug/RobotFindBall", rerun::TextLog(msg));
    };
    log("RobotFindBall onStart");

    if (brain->data->ballDetected)
    {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }
    _turnDir = brain->data->ball.yawToRobot > 0 ? 1.0 : -1.0;

    return NodeStatus::RUNNING;
}

NodeStatus RobotFindBall::onRunning()
{
    auto log = [=](string msg) {
        // brain->log->setTimeNow();
        // brain->log->log("debug/RobotFindBall", rerun::TextLog(msg));
    };
    log("RobotFindBall onRunning");

    if (brain->data->ballDetected)
    {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    double vyawLimit;
    getInput("vyaw_limit", vyawLimit);

    double vx = 0;
    double vy = 0;
    double vtheta = 0;
    if (brain->data->ball.range < 0.3)
    { 
      // vx = cap(-brain->data->ball.posToRobot.x, 0.2, -0.2);
      // vy = cap(-brain->data->ball.posToRobot.y, 0.2, -0.2);
    }
    // vtheta = _turnDir > 0 ? vyawLimit : -vyawLimit;
    brain->client->setVelocity(0, 0, vyawLimit * _turnDir);
    return NodeStatus::RUNNING;
}

void RobotFindBall::onHalted()
{
    auto log = [=](string msg) {
        // brain->log->setTimeNow();
        // brain->log->log("debug/RobotFindBall", rerun::TextLog(msg));
    };
    log("RobotFindBall onHalted");
    _turnDir = 1.0;
}

NodeStatus CamFastScan::onStart()
{
    _cmdIndex = 0;
    _timeLastCmd = brain->get_clock()->now();
    brain->client->moveHead(_cmdSequence[_cmdIndex][0], _cmdSequence[_cmdIndex][1]);
    return NodeStatus::RUNNING;
}

NodeStatus CamFastScan::onRunning()
{
    double interval = getInput<double>("msecs_interval").value();
    if (brain->msecsSince(_timeLastCmd) < interval) return NodeStatus::RUNNING;

    // else 
    if (_cmdIndex >= 6) return NodeStatus::SUCCESS;

    // else
    _cmdIndex++;
    _timeLastCmd = brain->get_clock()->now();
    brain->client->moveHead(_cmdSequence[_cmdIndex][0], _cmdSequence[_cmdIndex][1]);
    return NodeStatus::RUNNING;
}

NodeStatus TurnOnSpot::onStart()
{
    _timeStart = brain->get_clock()->now();
    _lastAngle = brain->data->robotPoseToOdom.theta;
    _cumAngle = 0.0;

    bool towardsBall = false;
    _angle = getInput<double>("rad").value();
    getInput("towards_ball", towardsBall);
    if (towardsBall) {
        double ballPixX = (brain->data->ball.boundingBox.xmin + brain->data->ball.boundingBox.xmax) / 2;
        _angle = fabs(_angle) * (ballPixX < brain->config->camPixX / 2 ? 1 : -1);
    }

    brain->client->setVelocity(0, 0, _angle, false, false, true);
    return NodeStatus::RUNNING;
}

NodeStatus TurnOnSpot::onRunning()
{
    double curAngle = brain->data->robotPoseToOdom.theta;
    double deltaAngle = toPInPI(curAngle - _lastAngle);
    _lastAngle = curAngle;
    _cumAngle += deltaAngle;
    double turnTime = brain->msecsSince(_timeStart);
    // brain->log->log("debug/turn_on_spot", rerun::TextLog(format(
    //     "angle: %.2f, cumAngle: %.2f, deltaAngle: %.2f, time: %.2f",
    //     _angle, _cumAngle, deltaAngle, turnTime
    // )));
    if (
        fabs(_cumAngle) - fabs(_angle) > -0.1
        || turnTime > _msecLimit
    ) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    // else 
    brain->client->setVelocity(0, 0, (_angle - _cumAngle)*2);
    return NodeStatus::RUNNING;
}

NodeStatus MoveToPoseOnField::tick()
{
    auto log = [=](string msg) {
        // brain->log->setTimeNow();
        // brain->log->log("debug/Move", rerun::TextLog(msg));
    };
    log("Move ticked");

    double tx, ty, ttheta, longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, xTolerance, yTolerance, thetaTolerance;
    getInput("x", tx);
    getInput("y", ty);
    getInput("theta", ttheta);
    getInput("long_range_threshold", longRangeThreshold);
    getInput("turn_threshold", turnThreshold);
    getInput("vx_limit", vxLimit);
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    getInput("vtheta_limit", vthetaLimit);
    getInput("x_tolerance", xTolerance);
    getInput("y_tolerance", yTolerance);
    getInput("theta_tolerance", thetaTolerance);
    bool avoidObstacle;
    getInput("avoid_obstacle", avoidObstacle);

    brain->client->moveToPoseOnField2(tx, ty, ttheta, longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, xTolerance, yTolerance, thetaTolerance, avoidObstacle);
    return NodeStatus::SUCCESS;
}

// Ready position is split by team size; both branches are HARDCODED by role
// (goalkeeper) and effective slot id (field players), no rank-by-alive.
//   numOfPlayers >= 4 (5v5):
//     ID 1: goalkeeper           ID 2: kickoff striker / central defender
//     ID 3: wide-left support / left flanker
//     ID 4: wide-right support / right flanker
//     ID 5: backstop
//   numOfPlayers <= 3 (3v3):
//     ID 1: goalkeeper           ID 2: striker at +laneY
//                                ID 3: striker at -laneY
//     X is derived from fd.circleRadius (field-dynamic); non-kickoff adds a
//     0.5 m safety margin outside the centre circle.
NodeStatus GoToReadyPosition::tick()
{
    double distTolerance, thetaTolerance;
    getInput("dist_tolerance", distTolerance);
    getInput("theta_tolerance", thetaTolerance);

    bool isKickoff = brain->tree->getEntry<bool>("gc_is_kickoff_side");
    auto fd        = brain->config->fieldDimensions;
    brain->tree->setEntry<bool>("is_ready", true);
    prtDebug("is Ready True");

    double tx = 0.0, ty = 0.0, ttheta = 0.0;
    double longRangeThreshold = 1.0;
    double turnThreshold      = 0.4;

    double vxLimit, vyLimit;
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    if (brain->distToBorder() > -1.0) {
        vxLimit = 0.5;
        vyLimit = 0.3;
    }
    double vthetaLimit = 1.3;
    bool avoidObstacle = true;

    if (brain->config->numOfPlayers >= 4) {
        // ---- 5v5 (or 4v4): goalkeeper detected by role (only one possible);
        //      everyone else slots by effective tactical id (= tacticalSlotId
        //      if a sub, otherwise playerId).
        const std::string role     = brain->tree->getEntry<std::string>("player_role");
        const int slotId           = brain->config->effectiveSlotId();
        const double readyRadius   = std::max(fd.circleRadius, 1.5);
        const double safeHalfWidth = std::max(0.0, fd.width / 2.0 - 0.7);

        const bool isPenalty5v5  = brain->tree->getEntry<std::string>("gc_real_game_sub_state") == "PENALTY_KICK";
        const bool ourPenalty5v5 = isPenalty5v5 && brain->tree->getEntry<bool>("gc_is_sub_state_kickoff_side");

        if (role == "goal_keeper") {
            // Goalkeeper sits on the goal-area boundary (role-based — works
            // regardless of which playerId is configured as keeper, including subs).
            tx = -fd.length / 2.0 + fd.goalAreaLength;
            ty = 0.0;
        }
        else if (ourPenalty5v5) {
            // Our penalty: slot 2 = kicker behind penalty spot; others wait mid-field.
            const double safeY = std::min(fd.width * 0.2, safeHalfWidth);
            switch (slotId) {
            case 2:  tx = fd.length / 2.0 - fd.penaltyDist - 0.3; ty =  0.0;  break;
            case 3:  tx = 0.0;  ty =  safeY; break;
            case 4:  tx = 0.0;  ty = -safeY; break;
            default: tx = 0.0;  ty =  0.0;   break;
            }
        }
        else if (isPenalty5v5) {
            // Opponent penalty: hold a four-player defensive column, with the
            // outer pair wider than the existing inner pair.
            const double defenseWideY   = std::min(fd.width * 0.24, safeHalfWidth);
            const double defenseOuterY  = std::min(3.2 * fd.width / 9.0, safeHalfWidth);
            const double defenseColumnX = -std::max(fd.circleRadius + 0.8, fd.length * 0.18);
            switch (slotId) {
            case 2:  tx = defenseColumnX; ty =  defenseOuterY; break;
            case 3:  tx = defenseColumnX; ty =  defenseWideY; break;
            case 4:  tx = defenseColumnX; ty = -defenseWideY; break;
            case 5:  tx = defenseColumnX; ty = -defenseOuterY; break;
            default: tx = defenseColumnX; ty =  0.0;           break;
            }
        }
        else if (isKickoff) {
            // Our kickoff formation. Field-relative so it scales M/L correctly.
            const double wideY       = std::min(fd.width * 0.31, safeHalfWidth);
            const double kickY       = std::min(fd.width * 0.06, safeHalfWidth);
            const double kickX       = -std::max(0.5, readyRadius - 0.2);
            const double supportX    = -(readyRadius + 0.10);
            const double lowSupportX = -(readyRadius + 0.60);
            const double backstopX   = -fd.length / 2.0 + fd.penaltyAreaLength;

            switch (slotId) {
            case 2: tx = kickX;       ty = -kickY; break;  // kickoff striker, near centre spot
            case 3: tx = supportX;    ty =  wideY; break;  // wide-left support
            case 4: tx = lowSupportX; ty = -wideY; break;  // wide-right support, slightly deeper
            case 5: tx = backstopX;   ty =  0.0;   break;  // backstop on penalty-area line
            default: tx = backstopX;  ty = 0.0;    break;  // unexpected ID/sub-without-tactical-slot falls to backstop
            }
        }
        else {
            // Opponent kickoff: defensive shape — column + backstop. Field-relative.
            const double defenseWideY        = std::min(fd.width * 0.24, safeHalfWidth);
            const double defenseColumnX      = -std::max(fd.circleRadius + 0.8, fd.length * 0.18);
            const double frontGoalDefenderX  = -fd.length / 2.0 + fd.penaltyAreaLength + 0.4;

            switch (slotId) {
            case 2: tx = defenseColumnX;     ty =  0.0;          break;  // central defender
            case 3: tx = defenseColumnX;     ty =  defenseWideY; break;  // left flanker
            case 4: tx = defenseColumnX;     ty = -defenseWideY; break;  // right flanker
            case 5: tx = frontGoalDefenderX; ty =  0.0;          break;  // backstop in front of goal
            default: tx = frontGoalDefenderX; ty = 0.0;          break;
            }
        }

        // Face the ball from the READY position in FIELD-frame coordinates.
        if (brain->data->ballDetected) {
            ttheta = atan2(brain->data->ball.posToField.y - ty,
                           brain->data->ball.posToField.x - tx);
        } else {
            ttheta = 0.0;   // ball not seen → face +X (opponent goal)
        }
    }
    else {
        // ---- 3v3: hardcoded by role (goalkeeper) and slotId (strikers) ----
        //   ID 1: goalkeeper           ID 2: striker at +laneY
        //                              ID 3: striker at -laneY
        const std::string role     = brain->tree->getEntry<std::string>("player_role");
        const int slotId           = brain->config->effectiveSlotId();
        const double safeHalfWidth = std::max(0.0, fd.width / 2.0 - 0.7);
        const double laneY         = std::min(1.5 * fd.width / 9.0, safeHalfWidth);
        const double kickoffX      = -fd.circleRadius;            // at the circle edge
        const double defenseX      = -(fd.circleRadius + 0.5);    // 0.5 m safety outside circle

        const bool isPenalty    = brain->tree->getEntry<std::string>("gc_real_game_sub_state") == "PENALTY_KICK";
        const bool ourPenalty   = isPenalty && brain->tree->getEntry<bool>("gc_is_sub_state_kickoff_side");

        if (role == "goal_keeper") {
            tx = -fd.length / 2.0 + fd.goalAreaLength;
            ty = 0.0;
        }
        else if (ourPenalty) {
            // Our penalty kick: kicker (slot 2) stands 0.3 m behind the penalty spot,
            // facing goal.  Other strikers wait at center field — outside penalty area
            // and behind the ball as required by the rules.
            switch (slotId) {
            case 2:  tx = fd.length / 2.0 - fd.penaltyDist - 0.3; ty = 0.0; break;
            default: tx = 0.0;                                      ty = 0.0; break;
            }
        }
        else if (isPenalty) {
            // Opponent penalty: strikers hold mid-field position; GK handles the block.
            switch (slotId) {
            case 2:  tx = defenseX; ty =  laneY; break;
            case 3:  tx = defenseX; ty = -laneY; break;
            default: tx = defenseX; ty =  0.0;   break;
            }
        }
        else if (isKickoff) {
            switch (slotId) {
            case 2:  tx = kickoffX; ty =  laneY; break;
            case 3:  tx = kickoffX; ty = -laneY; break;
            default: tx = defenseX; ty =  0.0;   break;  // unexpected ID: park behind centre with 0.5 m safety
            }
        }
        else {
            switch (slotId) {
            case 2:  tx = defenseX; ty =  laneY; break;
            case 3:  tx = defenseX; ty = -laneY; break;
            default: tx = defenseX; ty =  0.0;   break;  // unexpected ID: park behind centre with 0.5 m safety
            }
        }

        if (brain->data->ballDetected) {
            ttheta = atan2(brain->data->ball.posToField.y - ty,
                           brain->data->ball.posToField.x - tx);
        } else {
            ttheta = 0.0;
        }
    }

    brain->client->moveToPoseOnField2(
        tx, ty, ttheta,
        longRangeThreshold, turnThreshold,
        vxLimit, vyLimit, vthetaLimit,
        distTolerance / 3, distTolerance / 1.5, 0.1,
        avoidObstacle
    );
    return NodeStatus::SUCCESS;
}


NodeStatus GoBackInField::tick()
{
    auto log = [=](string msg) {
        brain->log->setTimeNow();
        brain->log->log("debug/GoBackInField", rerun::TextLog(msg));
    };
    log("GoBackInField ticked");

    double valve;
    getInput("valve", valve);
    double vx = 0; 
    double vy = 0; 
    double dir = 0;
    auto fd = brain->config->fieldDimensions;
    if (brain->data->robotPoseToField.x > fd.length / 2.0 - valve) dir = - M_PI;
    else if (brain->data->robotPoseToField.x < - fd.length / 2.0 + valve) dir = 0;
    else if (brain->data->robotPoseToField.y > fd.width / 2.0 + valve) dir = - M_PI / 2.0;
    else if (brain->data->robotPoseToField.y < - fd.width / 2.0 - valve) dir = M_PI / 2.0;
    else { 
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    
    double dir_r = toPInPI(dir - brain->data->robotPoseToField.theta);
    vx = 0.4 * cos(dir_r);
    vy = 0.4 * sin(dir_r);
    brain->client->setVelocity(vx, vy, 0, false, false, false);
    return NodeStatus::SUCCESS;
}

NodeStatus WaveHand::tick()
{
    string action;
    getInput("action", action);
    if (action == "start")
        brain->client->waveHand(true);
    else
        brain->client->waveHand(false);
    return NodeStatus::SUCCESS;
}

NodeStatus MoveHead::tick()
{
    double pitch, yaw;
    getInput("pitch", pitch);
    getInput("yaw", yaw);
    brain->client->moveHead(pitch, yaw);
    return NodeStatus::SUCCESS;
}

NodeStatus CheckAndStandUp::tick()
{
    // Raw planner indices from the supplied working firmware demo.
    constexpr int kSuppressed = 2, kFallen = 1, kRetry = 10, kReady = 8, kSoccerReady = 20;
    if (brain->tree->getEntry<bool>("gc_is_under_penalty") || brain->data->currentRobotModeIndex == kSuppressed) {
        brain->data->recoveryPerformedRetryCount = 0;
        brain->data->recoveryPerformed = false;
        brain->log->log("recovery", rerun::TextLog("reset recovery"));
        return NodeStatus::SUCCESS;
    }
    brain->log->log("recovery", rerun::TextLog(format("Recovery retry count: %d, recoveryPerformed: %d recoveryState: %d currentRobotModeIndex: %d", brain->data->recoveryPerformedRetryCount, brain->data->recoveryPerformed, brain->data->recoveryState, brain->data->currentRobotModeIndex)));

    if (!brain->data->recoveryPerformed &&
        brain->data->recoveryState == RobotRecoveryState::HAS_FALLEN &&
        // brain->data->isRecoveryAvailable && 
        brain->data->currentRobotModeIndex == kFallen &&
        brain->data->recoveryPerformedRetryCount < brain->get_parameter("recovery.retry_max_count").get_value<int>()) {
        brain->client->standUp();
        brain->data->recoveryPerformed = true;
        brain->speak("Trying to stand up");
        brain->log->log("recovery", rerun::TextLog(format("Recovery retry count: %d", brain->data->recoveryPerformedRetryCount)));
        return NodeStatus::SUCCESS;
    }

    if (brain->data->recoveryPerformed && brain->data->currentRobotModeIndex == kRetry) {
        brain->data->recoveryPerformedRetryCount +=1;
        brain->data->recoveryPerformed = false;
        brain->log->log("recovery", rerun::TextLog(format("Add retry count: %d", brain->data->recoveryPerformedRetryCount)));
    }


    if (brain->data->recoveryState == RobotRecoveryState::IS_READY &&
        (brain->data->currentRobotModeIndex == kReady || brain->data->currentRobotModeIndex == kSoccerReady)) {
        brain->data->recoveryPerformedRetryCount = 0;
        brain->data->recoveryPerformed = false;
        brain->log->log("recovery", rerun::TextLog("Reset recovery, recoveryState: " + to_string(static_cast<int>(brain->data->recoveryState))));
    }

    return NodeStatus::SUCCESS;
}


NodeStatus CalibrateOdom::tick()
{
    double x, y, theta;
    getInput("x", x);
    getInput("y", y);
    getInput("theta", theta);

    brain->calibrateOdom(x, y, theta);
    return NodeStatus::SUCCESS;
}

NodeStatus PrintMsg::tick()
{
    Expected<std::string> msg = getInput<std::string>("msg");
    if (!msg)
    {
        throw RuntimeError("missing required input [msg]: ", msg.error());
    }
    std::cout << "[MSG] " << msg.value() << std::endl;
    return NodeStatus::SUCCESS;
}

NodeStatus PlaySound::tick()
{
    string sound;
    getInput("sound", sound);
    bool allowRepeat;
    getInput("allow_repeat", allowRepeat);
    brain->playSound(sound, allowRepeat);
    return NodeStatus::SUCCESS;
}

NodeStatus Speak::tick()
{
    const string lastText;
    string text;
    getInput("text", text);
    if (text == lastText) return NodeStatus::SUCCESS;

    brain->speak(text, false);
    return NodeStatus::SUCCESS;
}

NodeStatus newGoalieDecide::tick()
{
    double chaseRangeThreshold;
    getInput("chase_threshold", chaseRangeThreshold);
    string lastDecision, position;
    getInput("decision_in", lastDecision);
    getInput("position", position);

    double kickDir = brain->data->kickDir;
    double dir_rb_f = brain->data->robotBallAngleToField;
    auto ball = brain->data->ball;
    double ballRange = ball.range;
    double ballYaw = ball.yawToRobot;
    double ballX = ball.posToRobot.x;
    double ballY = ball.posToRobot.y;
    bool angleGoodForKick = (dir_rb_f < kickDir + 1.4 && dir_rb_f > kickDir - 1.4);

    bool avoidPushing;
    double kickAoSafeDist;
    brain->get_parameter("obstacle_avoidance.avoid_during_kick", avoidPushing);
    brain->get_parameter("obstacle_avoidance.kick_ao_safe_dist", kickAoSafeDist);
    bool avoidKick = avoidPushing
        && brain->data->robotPoseToField.x < brain->config->fieldDimensions.length / 2 - brain->config->fieldDimensions.goalAreaLength
        && brain->distToObstacle(brain->data->ball.yawToRobot) < kickAoSafeDist;

    double deltaDir = toPInPI(kickDir - dir_rb_f);
    auto now = brain->get_clock()->now();
    auto dt = brain->msecsSince(timeLastTick);
    bool reachedKickDir =
        deltaDir * lastDeltaDir <= 0
        && fabs(deltaDir) < M_PI / 6
        && dt < 100;
    reachedKickDir = reachedKickDir || fabs(deltaDir) < 0.1;
    timeLastTick = now;
    lastDeltaDir = deltaDir;

    string newDecision;
    auto color = 0xFFFFFFFF;
    bool iKnowBallPos = brain->tree->getEntry<bool>("ball_location_known");
    bool tmBallPosReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    if (!(iKnowBallPos || tmBallPosReliable))
    {
        newDecision = "find";
        color = 0xFFFFFFFF;
    } else if (ball.posToField.x > -3.5) {
        _chaseCondActive = false;
        newDecision = "retreat";
        color = 0x00FFFFFF;
    } else if (ballRange > chaseRangeThreshold * (lastDecision == "chase" ? 0.9 : 1.0))
    {
        if (!_chaseCondActive) {
            _chaseCondActive = true;
            _chaseCondStart = now;
        }
        bool chaseReady = brain->msecsSince(_chaseCondStart) >= 1000.0;
        if (chaseReady) {
            newDecision = "chase";
            color = 0x0000FFFF;
        } else {
            newDecision = "retreat";
        }
    } else if (
        ((angleGoodForKick && !brain->data->isFreekickKickingOff) || reachedKickDir)
        && brain->data->ballDetected
        && fabs(brain->data->ball.yawToRobot) < M_PI / 2.
        && !avoidKick
    ) {
        if (brain->data->kickType == "cross") newDecision = "cross";
        else newDecision = "kick";
        color = 0x00FF00FF;
        brain->data->isFreekickKickingOff = false;
    }
    else
    {
        newDecision = "adjust";
        color = 0xFFFF00FF;
    }

    setOutput("decision_out", newDecision);
    brain->log->logToScreen(
        "tree/Decide",
        format(
            "Decision: %s ballrange: %.2f ballyaw: %.2f ballX: %.2f ballY: %.2f kickDir: %.2f rbDir: %.2f angleGoodForKick: %d",
            newDecision.c_str(), ballRange, ballYaw, ballX, ballY, kickDir, dir_rb_f, angleGoodForKick
        ),
        color
    );
    return NodeStatus::SUCCESS;
}

NodeStatus Y_Keeper::tick()
{
    double longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, xTolerance, yTolerance, thetaTolerance;
    getInput("long_range_threshold", longRangeThreshold);
    getInput("turn_threshold", turnThreshold);
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    getInput("vtheta_limit", vthetaLimit);
    getInput("x_tolerance", xTolerance);
    getInput("y_tolerance", yTolerance);
    getInput("theta_tolerance", thetaTolerance);
 
    double y_pose = 0.0;
    double theta = 0.0;
    bool ballLocationKnown = brain->tree->getEntry<bool>("ball_location_known");
    if (ballLocationKnown) {
        y_pose = brain->data->ball.posToField.y;
        theta = brain->data->robotBallAngleToField;
    } else {
        bool foundTeammateBall = false;
        for (int i = 0; i < HL_MAX_NUM_PLAYERS; i++) {
            if (i == brain->config->playerId - 1) continue;
            auto status = brain->data->tmStatus[i];
            if (status.isAlive && status.ballLocationKnown) {
                brain->data->ball.posToField = status.ballPosToField;
                y_pose = brain->data->ball.posToField.y;
                theta = brain->data->robotBallAngleToField;
                foundTeammateBall = true;
                break;
            }
        }

        if (!foundTeammateBall) {
            y_pose = brain->data->ball.posToField.y;
            theta = brain->data->robotBallAngleToField;
        }
    }

    longRangeThreshold = 100;
    turnThreshold = 3.14;

    // Goalie sits 1 m in front of the goal line (on the goal-area boundary).
    // Previously hardcoded to -10 m which was L-field tuned and walked the
    // goalie off the back of any smaller field. Now field-relative.
    auto fd = brain->config->fieldDimensions;
    const double targetX = -fd.length / 2.0 + fd.goalAreaLength;

    brain->client->moveToPoseOnField(
        targetX, y_pose / 3, theta,
        longRangeThreshold, turnThreshold,
        vxLimit, vyLimit, vthetaLimit,
        xTolerance, yTolerance, thetaTolerance
    );
    return NodeStatus::SUCCESS;
}

NodeStatus GoToFreekickPositionDefender::onStart() {
    // brain->log->log("debug/freekick_position/onStart", rerun::TextLog(format("stage onStart")));
    _isInFinalAdjust = false;
    return NodeStatus::RUNNING;
}

NodeStatus GoToFreekickPositionDefender::onRunning() {
    auto log = [=](string msg) {
        // brain->log->setTimeNow();
        // brain->log->log("debug/GoToFreekickPosition", rerun::TextLog(msg));
    };
    log("running");

    string side;
    getInput("side", side);
    if (side !="attack" && side != "defense") return NodeStatus::SUCCESS;
    
    Pose2D targetPose;
    auto fd = brain->config->fieldDimensions;
    auto ballPos = brain->data->ball.posToField;
    auto robotPose = brain->data->robotPoseToField;

    if (side == "attack") {
        // Dynamic support distance: closer if ball already in opponent half, else stay further back.
        double targetDir = brain->data->kickDir;
        double baseDist;
        getInput("attack_dist", baseDist);
        double supportDist = (ballPos.x > 0 ? baseDist * 0.6 : max(baseDist * 0.9, baseDist * 0.8));
        targetPose.x = ballPos.x - supportDist * cos(targetDir);
        targetPose.y = ballPos.y - supportDist * sin(targetDir);
        targetPose.y += (ballPos.y >= 0 ? 0.25 : -0.25); // small lateral lane
        targetPose.x = min(targetPose.x, fd.length / 2.0 - 0.5);
        targetPose.x = max(targetPose.x, -fd.length / 2.0 + fd.goalAreaLength);
        targetPose.theta = targetDir;
    } else if (side == "defense") {
        // Position between our goal and ball:
        // If ball on opponent half (ball.x > 0): halfway (0.5); else quarter (0.25).
        double goalX = -fd.length / 2.0;
        double goalY = 0.0;
        double dx = ballPos.x - goalX;
        double dy = ballPos.y - goalY;
        double factor = (ballPos.x > 0 ? 0.5 : 0.25);
        double px = goalX + dx * factor;
        double py = goalY + dy * factor;

        // Clamp: don't sit inside goal / outside penalty width
        px = max(px, goalX + 0.8); // safety from goal line
        double lateralLimit = fd.penaltyAreaWidth / 2.0 - 0.1;
        py = cap(py, lateralLimit, -lateralLimit);

        targetPose.x = px;
        targetPose.y = py;
        targetPose.theta = atan2(ballPos.y - py, ballPos.x - px);
    }

    double dist = norm(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
    double deltaDir = toPInPI(targetPose.theta - robotPose.theta);

    if (dist < 0.2 && fabs(deltaDir) < 0.1) {
        brain->client->setVelocity(0, 0, 0);
        return NodeStatus::SUCCESS;
    }

    if (!brain->get_parameter("obstacle_avoidance.enable_freekick_avoid").as_bool() || dist < 1.0 || _isInFinalAdjust) {
        _isInFinalAdjust = true; 
        auto targetPose_r = brain->data->field2robot(targetPose);

        double vx = targetPose_r.x;
        double vy = targetPose_r.y;
        double vtheta = brain->data->ball.yawToRobot * 4.0; 

        double linearFactor = 1 / (1 + exp(3 * (brain->data->ball.range * fabs(brain->data->ball.yawToRobot)) - 3)); 
        vx *= linearFactor;
        vy *= linearFactor;

        Line path = {robotPose.x, robotPose.y, targetPose.x, targetPose.y};
        if (pointMinDistToLine(Point2D({ballPos.x, ballPos.y}), path) < 0.5 && brain->data->ball.range < 1.0) {
            vx = min(0.0, vx);
            vy = vy >= 0 ? vy + 0.1: vy - 0.1;
        }

        double vxLimit, vyLimit;
        getInput("vx_limit", vxLimit);
        getInput("vy_limit", vyLimit);
        vx = cap(vx, vxLimit, -1.0);    
        vy = cap(vy, vyLimit, -vyLimit);    

        brain->client->setVelocity(vx, vy, vtheta, false, false, false);
        return NodeStatus::RUNNING;
    }

    double longRangeThreshold = 1.0;
    double turnThreshold = 0.4;
    double vxLimit = 0.6;
    double vyLimit = 0.5;
    double vthetaLimit = 1.5;
    bool avoidObstacle = true;
    brain->client->moveToPoseOnField3(
        targetPose.x, targetPose.y, targetPose.theta,
        longRangeThreshold, turnThreshold,
        vxLimit, vyLimit, vthetaLimit,
        0.2, 0.2, 0.1, avoidObstacle
    );

    return NodeStatus::RUNNING;
}

void GoToFreekickPositionDefender::onHalted() {
    // brain->log->log("debug/freekick_position/onHault", rerun::TextLog(format("stage OnHalted")));
}


NodeStatus DefenderDecide::tick()
{
 
    double chaseRangeThreshold;
    getInput("chase_threshold", chaseRangeThreshold);
    string lastDecision, position;
    getInput("decision_in", lastDecision);

    double kickDir = brain->data->kickDir;
    double dir_rb_f = brain->data->robotBallAngleToField;
    auto goalPostAngles = brain->getGoalPostAngles(0.3);
    double theta_l = goalPostAngles[0];
    double theta_r = goalPostAngles[1];
    bool angleIsGood = (dir_rb_f > -M_PI / 2 && dir_rb_f < M_PI / 2);
    double ballRange = brain->data->ball.range;
    double ballYaw = brain->data->ball.yawToRobot;
 
    string newDecision;
    auto color = 0xFFFFFFFF; // for log
    if (!brain->tree->getEntry<bool>("ball_location_known"))
    {
        newDecision = "find";
        color = 0x0000FFFF;
    }
    else if (brain->data->ball.posToField.x > 3 - static_cast<double>(lastDecision == "retreat"))
    {
        newDecision = "retreat";
        color = 0xFF00FFFF;
    }
    else if (ballRange > chaseRangeThreshold * (lastDecision == "chase" ? 0.9 : 1.0))
    {
        newDecision = "chase";
        color = 0x00FF00FF;
    }
    else if (angleIsGood )
    {
        newDecision = "kick";
        color = 0x00FFFFFF;
    }   
    else
    {
        newDecision = "adjust";
        color = 0x00FFFFFF;
    }
 
    setOutput("decision_out", newDecision);
    brain->log->logToScreen("tree/Decide",
                            format("Decision: %s ballrange: %.2f ballyaw: %.2f kickDir: %.2f rbDir: %.2f angleIsGood: %d", newDecision.c_str(), ballRange, ballYaw, kickDir, dir_rb_f, angleIsGood),
                            color);
    return NodeStatus::SUCCESS;
}

NodeStatus DefenceChase::tick()
{
    double longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, xTolerance, yTolerance, thetaTolerance;
    getInput("long_range_threshold", longRangeThreshold);
    getInput("turn_threshold", turnThreshold);
    getInput("vx_limit", vxLimit);
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    getInput("vtheta_limit", vthetaLimit);
    getInput("x_tolerance", xTolerance);
    getInput("y_tolerance", yTolerance);
    getInput("theta_tolerance", thetaTolerance);
 
    double y_pose = brain->data->ball.posToField.y;
    double theta = brain->data->robotBallAngleToField;
    longRangeThreshold = 100;
    turnThreshold = 3.14;
 
    brain->client->moveToPoseOnField(-2.0, y_pose, theta, longRangeThreshold, turnThreshold, vxLimit, vyLimit, vthetaLimit, xTolerance, yTolerance, thetaTolerance);
    return NodeStatus::SUCCESS;
}

// 5v5 dynamic defender positioning.
//
// Two-defender layout (5v5 normal):
//   The real goal is centred on (-fd.length/2, 0). For each defender, we
//   compute an "imaginary goal" whose centre is shifted along Y; the defender
//   then mirrors the ball.y around that shifted centre with `mirror_fraction`.
//
//   Ball on OPPONENT half (0 <= ball.x <= fd.length/4):
//     defender_close defends goal shifted to +fd.goalWidth/3 (left lane)
//     defender_far   defends goal shifted to -fd.goalWidth/3 (right lane)
//     Their x positions are independently offset from goalieFrontX.
//
//   Ball deep on opponent side (ball.x > fd.length/4):
//     defender_close advances to the midline (x=0) and y-keeps ball.y/3
//     defender_far stays on its anchor x and holds the goal shifted toward
//     sign(ball.y) by fd.goalWidth/3.
//
//   Ball on OUR half (ball.x < 0):
//     Within |ball.y| <= fd.circleRadius, keep the fixed left/right split:
//       defender_close → +1/3 (left), defender_far → -1/3 (right)
//     Outside that centre strip, both shift toward sign(ball.y):
//       defender_close → +2/3 toward ball side, on its advanced hold x
//       defender_far   → +1/3 toward ball side, on its deep anchor x
//
// One-defender layout (4-robot fallback / N=3 strikers):
//   Its existing field-size-keyed x formula is unchanged; y mirrors ball.y/3.
NodeStatus DefenderPosition::tick()
{
    auto log = [=](std::string msg) {
        brain->log->setTimeNow();
        brain->log->log("debug/DefenderPosition", rerun::TextLog(msg));
    };

    double closeGoalieFrontOffset, farGoalieFrontOffset;
    double mirrorFraction, oppQuarterFraction, singleDefXFraction;
    double vxLimit, vyLimit, vthetaLimit, xTol, yTol, thetaTol;
    getInput("close_goalie_front_offset", closeGoalieFrontOffset);
    getInput("far_goalie_front_offset",   farGoalieFrontOffset);
    getInput("mirror_fraction",      mirrorFraction);
    getInput("opp_quarter_fraction", oppQuarterFraction);
    getInput("single_def_x_fraction", singleDefXFraction);
    getInput("vx_limit", vxLimit);
    getInput("vy_limit", vyLimit);
    getInput("vtheta_limit", vthetaLimit);
    getInput("x_tolerance", xTol);
    getInput("y_tolerance", yTol);
    getInput("theta_tolerance", thetaTol);

    auto fd      = brain->config->fieldDimensions;
    auto ballPos = brain->data->ball.posToField;
    auto myRole  = brain->tree->getEntry<std::string>("my_striker_role");

    const double goalX        = -fd.length / 2.0;
    const double goalieFrontX = goalX + fd.goalAreaLength; // goalie's natural x
    const double thirdGoal    = fd.goalWidth / 3.0;
    const double maxY         = fd.width / 2.0 - 0.3;       // stay inside field

    // Each named defender has an independent offset from the goalie's natural x.
    // Adult field: goalieFrontX=-6.0, closeHoldX=-3.5, farHoldX=-4.5.
    const double closeHoldX = goalieFrontX + closeGoalieFrontOffset;
    const double farHoldX   = goalieFrontX + farGoalieFrontOffset;

    // Preserve the existing single-defender fallback formula independently.
    const double singleDefenderOffset = (fd.length >= 18.0) ? 2.5 : 1.5;

    double targetX = 0.0;
    double targetY = 0.0;
    std::string subState = "init";

    if (myRole == "defender") {
        // Single-defender fallback (4-robot setup): retain its legacy x formula
        // and y-keep across the field.
        (void)singleDefXFraction; // legacy port no longer used
        targetX = goalieFrontX + singleDefenderOffset;
        targetY = ballPos.y * mirrorFraction;
        subState = "single_def";
    } else {
        const bool isClose = (myRole == "defender_close");
        const bool ballOnOppHalf = (ballPos.x >= 0.0);
        const bool ballDeepInOpp = ballOnOppHalf && (ballPos.x > fd.length * oppQuarterFraction);

        if (ballDeepInOpp && isClose) {
            // Ball deep in opp quarter: defender_close pushes up to midline.
            targetX = 0.0;
            targetY = ballPos.y * mirrorFraction;
            subState = "opp_quarter_midline";
        } else {
            // Imaginary-goal-mirror logic.
            double imaginaryGoalY;
            if (ballOnOppHalf) {
                if (ballDeepInOpp) {
                    // Ball deep in opp quarter: defender_far holds an imaginary
                    // goal shifted toward the ball side (defender_close took midline above).
                    double side = (ballPos.y >= 0.0) ? +1.0 : -1.0;
                    imaginaryGoalY = side * thirdGoal;
                    subState = "opp_deep_far_only";
                } else {
                    // Ball on opp half (not deep): the two imaginary goals split
                    // left/right of the real goal while the defenders keep their
                    // independently staggered x positions.
                    imaginaryGoalY = isClose ? +thirdGoal : -thirdGoal;
                    subState = "opp_half_split";
                }
            } else {
                // Ball in our half: preserve the fixed left/right split through
                // the centre-circle-width strip. Outside it, both imaginary goals
                // shift to the ball side, with defender_close on the wider 2× arm.
                const bool ballInCenterStrip =
                    std::fabs(ballPos.y) <= fd.circleRadius;
                if (ballInCenterStrip) {
                    imaginaryGoalY = isClose ? +thirdGoal : -thirdGoal;
                    subState = "our_half_center_split";
                } else {
                    double side = (ballPos.y > 0.0) ? +1.0 : -1.0;
                    imaginaryGoalY =
                        isClose ? side * (2.0 * thirdGoal) : side * thirdGoal;
                    subState = "our_half_shifted";
                }
            }

            // Outside the close defender's deep-opponent midline push, both roles
            // keep their independent goalieFrontX-relative x positions in all zones.
            targetX = isClose ? closeHoldX : farHoldX;
            targetY = imaginaryGoalY + (ballPos.y - imaginaryGoalY) * mirrorFraction;
        }
    }

    targetY = std::clamp(targetY, -maxY, maxY);
    // Face the ball from this defending pose
    double theta = brain->data->robotBallAngleToField;

    log(format(
        "role=%s sub=%s ball=(%.2f,%.2f) target=(%.2f,%.2f) theta=%.2f",
        myRole.c_str(), subState.c_str(),
        ballPos.x, ballPos.y, targetX, targetY, theta
    ));

    const double longRangeThreshold = 1.5;
    const double turnThreshold      = 0.4;
    brain->client->moveToPoseOnField(
        targetX, targetY, theta,
        longRangeThreshold, turnThreshold,
        vxLimit, vyLimit, vthetaLimit,
        xTol, yTol, thetaTol
    );
    return NodeStatus::SUCCESS;
}

namespace { // ================== Python-logic scorer (headerless) ==================

struct Vec2 { double x{0}, y{0}; };
struct Opp { Vec2 p; Vec2 v; };

struct Params {
    // defaults mirror your Python dict
    double goal_reward_gain    = 10.0; // og was 10
    // double goal_miss_tolerance = 0.6; og
    double goal_miss_tolerance = 0.6;
    double forward_bias        = 0.6;
    double back_kick_penalty   = 9.0; // og was 8
    double out_penalty         = 8.0;
    double near_post_repulse   = 0.18;
    double player_radius       = 1.20;
    double lane_clearance      = 0.25;
    double error_tol_margin    = 0.22;
    double block_sigma_lat     = 0.22;
    double block_decay_L       = 2.0;
    double k_dist              = 0.65;
    double k_lane              = 0.32;
    double jitter_deg          = 7.0;
    int    jitter_samples      = 5;
    double yaw_rate_max        = 3.0;
    double vmax                = 1.7;
    double tau_settle          = 0.12;
    double v_ball              = 8.0;
    double lambda_reach        = 0.6;
    double lambda_aim          = 0.6;
    double angle_sticky_prev   = 0.0;
    double opp_react_delay     = 0.25;
    double horizon_cap         = 2.5;
    double w_flight_time       = 1.0;
    double w_open_space        = 2.6;
    double open_space_D        = 3.2;
    double w_flank             = 3.8;
    double min_kick_clearance  = 0.30;
    double max_kick_dist       = 3.0;
    bool   use_smoothed_peak   = true;
    double smooth_sigma_deg    = 8.0;
    int    smooth_win_deg      = 15;   // unused (we only implement gaussian smoothing here)
    double peak_margin         = 0.5;
};

struct Ctx {
    // field
    // double field_len{9.0}, field_wid{6.0}, goal_half{0.6}; og
    double field_len{22.0}, field_wid{14.0}, goal_half{1.2};
    // world
    Vec2 ball{};
    Vec2 robot{};
    double robot_th{0.0};
    std::vector<Opp> opps;
    // params
    Params p{};
    // sweep
    int a_min_deg{-120}, a_max_deg{120}, a_step_deg{1};
};

static inline double wrapPI(double a) {
    while (a >  M_PI) a -= 2.0*M_PI;
    while (a < -M_PI) a += 2.0*M_PI;
    return a;
}
static inline double clamp(double x, double lo, double hi) { return std::max(lo, std::min(hi, x)); }

static std::optional<std::pair<double,double>> rayEndForX(double x0, double y0, double th, double target_x) {
    const double c = std::cos(th), s = std::sin(th);
    if (c <= 1e-6) return std::nullopt;
    const double t = (target_x - x0) / c;
    if (t < 0.0) return std::nullopt;
    return std::make_pair(y0 + t*s, t);
}

static std::optional<double> earliestFieldExitT(double x0, double y0, double th,
                                                double maxDist, double fldLen, double fldWid)
{
    const double c = std::cos(th), s = std::sin(th);
    std::vector<double> ts;
    const double hx = fldLen/2.0, hy = fldWid/2.0;
    if (std::abs(c) > 1e-9) {
        const double tR = (+hx - x0) / c;
        const double tL = (-hx - x0) / c;
        if (tR > 0.0) ts.push_back(tR);
        if (tL > 0.0) ts.push_back(tL);
    }
    if (std::abs(s) > 1e-9) {
        const double tT = (+hy - y0) / s;
        const double tB = (-hy - y0) / s;
        if (tT > 0.0) ts.push_back(tT);
        if (tB > 0.0) ts.push_back(tB);
    }
    if (ts.empty()) return std::nullopt;
    const double tmin = *std::min_element(ts.begin(), ts.end());
    if (tmin > maxDist) return std::nullopt;
    return tmin;
}

static inline double effectiveLane(const Params& p) {
    return p.lane_clearance + p.player_radius + p.error_tol_margin;
}

struct BlockCost { double cost{0}; std::optional<double> minClear; };

static BlockCost opponentBlockCost(const Ctx& c, double th,
                                   std::optional<double> D_cap = std::nullopt,
                                   bool collect_min_clear = false)
{
    const auto& p = c.p;
    const double ct = std::cos(th), st = std::sin(th);
    double cost = 0.0;
    double min_clear = std::numeric_limits<double>::infinity();

    for (const auto& o : c.opps) {
        const double dx = o.p.x - c.ball.x;
        const double dy = o.p.y - c.ball.y;
        const double proj = dx*ct + dy*st;
        if (proj <= 0.0) continue;

        double t_ball = p.opp_react_delay + proj / std::max(1e-6, p.v_ball);
        t_ball = clamp(t_ball, 0.0, p.horizon_cap);

        const double oxp = o.p.x + o.v.x * t_ball;
        const double oyp = o.p.y + o.v.y * t_ball;

        const double dxp = oxp - c.ball.x;
        const double dyp = oyp - c.ball.y;
        const double projp = dxp*ct + dyp*st;
        if (projp <= 0.0) continue;
        if (D_cap.has_value() && projp > D_cap.value()) continue;

        const double lat = std::abs(-st*dxp + ct*dyp);
        if (collect_min_clear) min_clear = std::min(min_clear, lat);

        const double dist_gain = 1.0 + p.k_dist * (projp / 3.0);
        const double lane      = effectiveLane(p) + p.k_lane * projp;

        const double w_lat   = std::exp(-0.5*std::pow(lat / p.block_sigma_lat, 2.0));
        const double w_lane  = std::exp(-0.5*std::pow(lat / std::max(1e-6, lane), 2.0));
        const double w_ahead = std::exp(-projp / p.block_decay_L);

        cost += dist_gain * w_lat * w_lane * w_ahead;
    }

    BlockCost r; r.cost = cost;
    if (collect_min_clear && std::isfinite(min_clear)) r.minClear = min_clear;
    return r;
}

struct GoalTerms { double reward{0}; std::optional<double> y_at_goal; std::optional<double> t_hit; double flight_pen{0}; };

static GoalTerms goalTerms(const Ctx& c, double th) {
    GoalTerms gt;
    const double goalX = c.field_len/2.0;

    auto hit = rayEndForX(c.ball.x, c.ball.y, th, goalX);
    if (!hit) return gt;

    const double y_at_goal = hit->first;
    const double t_hit     = hit->second;
    gt.y_at_goal = y_at_goal;
    gt.t_hit     = t_hit;

    const double dist_to_goal_x = std::max(0.0, goalX - c.ball.x);
    const double shoot_gate = 1.0 / (1.0 + std::exp(1.2*(dist_to_goal_x - 4.5)));

    double reward = 0.0;
    if (-c.goal_half <= y_at_goal && y_at_goal <= c.goal_half) {
        reward = shoot_gate * c.p.goal_reward_gain * (1.0 + 0.2*std::exp(-t_hit/6.0));
    } else {
        const double dist_to_gap = std::max(0.0, std::abs(y_at_goal) - c.goal_half);
        if (dist_to_gap < c.p.goal_miss_tolerance) {
            reward = shoot_gate * c.p.goal_reward_gain * (1.0 - dist_to_gap/c.p.goal_miss_tolerance) * 0.35;
        }
    }

    const double flight_pen = c.p.w_flight_time * (t_hit / std::max(1e-6, c.p.v_ball));
    gt.reward = reward;
    gt.flight_pen = flight_pen;
    return gt;
}

static double lineOutPenalty(const Ctx& c, double th, std::optional<double> t_goal) {
    auto t_exit = earliestFieldExitT(c.ball.x, c.ball.y, th, c.p.max_kick_dist, c.field_len, c.field_wid);
    if (!t_exit) return 0.0;
    if (!t_goal) {
        return c.p.out_penalty * std::exp(-t_exit.value()/3.0);
    }
    if (t_exit.value() < t_goal.value() - 1e-6) {
        return c.p.out_penalty * std::exp(-t_exit.value()/3.0);
    }
    return 0.0;
}

static double postSafetyPenalty(const Ctx& c, std::optional<double> y_at_goal) {
    if (!y_at_goal) return 0.0;
    const double d = std::min(std::abs(y_at_goal.value() - c.goal_half),
                              std::abs(y_at_goal.value() + c.goal_half));
    if (d < c.p.near_post_repulse) {
        return (c.p.near_post_repulse - d)/c.p.near_post_repulse * 2.0;
    }
    return 0.0;
}

static double reachabilityCost(const Ctx& c, double th) {
    const double r_approach = 0.65;
    const double px = c.ball.x - r_approach*std::cos(th);
    const double py = c.ball.y - r_approach*std::sin(th);
    const double dx = px - c.robot.x;
    const double dy = py - c.robot.y;

    const double theta_to = std::atan2(dy, dx);
    const double t_turn  = std::abs(wrapPI(theta_to - c.robot_th)) / std::max(1e-6, c.p.yaw_rate_max);
    const double t_drive = std::hypot(dx, dy) / std::max(1e-6, c.p.vmax);
    const double t_align = std::abs(wrapPI(th - theta_to)) / std::max(1e-6, c.p.yaw_rate_max);
    const double t_reach = t_turn + t_drive + 0.5*t_align;
    const double t_aim   = std::abs(wrapPI(th - c.robot_th)) / std::max(1e-6, c.p.yaw_rate_max) + c.p.tau_settle;

    return c.p.lambda_reach*t_reach + c.p.lambda_aim*t_aim;
}

static double openSpaceReward(const Ctx& c, double th) {
    auto bc = opponentBlockCost(c, th, c.p.open_space_D, true);
    double reward = c.p.w_open_space * (1.0 / (1.0 + bc.cost));
    if (bc.minClear.has_value()) {
        reward += 0.5 * c.p.w_open_space * std::tanh((bc.minClear.value() - effectiveLane(c.p)) / 0.2);
    }
    return reward;
}

static double flankReward(const Ctx& c, double th) {
    const double L = 2.8;
    const double Yoff = 1.2;

    auto lane_cost_to = [&](double tx, double ty){
        const double t = std::atan2(ty - c.ball.y, tx - c.ball.x);
        return opponentBlockCost(c, t, L, false).cost;
    };
    const double cL = lane_cost_to(c.ball.x + L, c.ball.y + Yoff);
    const double cR = lane_cost_to(c.ball.x + L, c.ball.y - Yoff);
    const double sideiness = std::pow(std::sin(std::abs(th)), 2.0);
    const double base = 1.0 / (1.0 + std::min(cL, cR));
    return c.p.w_flank * sideiness * base;
}

static double rawScore(const Ctx& c, double th) {
    const double fwd = std::cos(th);
    const double forward = c.p.forward_bias * std::max(0.0, fwd);
    const double back    = c.p.back_kick_penalty * std::max(0.0, -fwd);

    const auto gt   = goalTerms(c, th);
    const double blk = opponentBlockCost(c, th).cost;
    const double outp= lineOutPenalty(c, th, gt.t_hit);
    const double post= postSafetyPenalty(c, gt.y_at_goal);
    const double reach = reachabilityCost(c, th);
    const double sticky= 0.6 * std::abs(wrapPI(th - c.p.angle_sticky_prev));
    const double openR = openSpaceReward(c, th);
    const double flankR= flankReward(c, th);

    double tight_pen = 0.0;
    // We’d need min_clear from openSpace; acceptable approximation: re-evaluate w/ collect true and cap=D
    auto bc_for_tight = opponentBlockCost(c, th, std::nullopt, true);
    if (bc_for_tight.minClear.has_value() && bc_for_tight.minClear.value() < c.p.min_kick_clearance) {
        tight_pen = 6.0 * (c.p.min_kick_clearance - bc_for_tight.minClear.value()) / c.p.min_kick_clearance;
    }

    return forward + gt.reward + openR + flankR
         - (blk + outp + post + back + reach + sticky + gt.flight_pen + tight_pen);
}

static double robustScore(const Ctx& c, double th) {
    const double sd = c.p.jitter_deg * M_PI / 180.0;
    const int n = std::max(1, c.p.jitter_samples);
    // symmetric integer offsets: i - (n/2)
    std::vector<int> ks(n);
    for (int i=0;i<n;i++) ks[i] = i - (n/2);

    std::vector<double> wts(n);
    for (int i=0;i<n;i++) wts[i] = std::exp(-0.5 * double(ks[i]*ks[i]));
    const double sw = std::accumulate(wts.begin(), wts.end(), 0.0);
    for (auto& w : wts) w /= std::max(1e-9, sw);

    double S = 0.0;
    for (int i=0;i<n;i++) S += wts[i] * rawScore(c, th + ks[i]*sd);
    return S;
}

static std::vector<double> gaussianSmooth(const std::vector<double>& x, double sigma_deg, int step_deg) {
    if (sigma_deg <= 0.0) return x;
    const double sigma_samp = std::max(1e-6, sigma_deg / std::max(1, step_deg));
    const int half = std::max(1, int(4.0 * sigma_samp));
    const int ksz = 2*half + 1;

    std::vector<double> w(ksz);
    for (int i=0;i<ksz;++i) {
        const double t = (i - half) / sigma_samp;
        w[i] = std::exp(-0.5 * t*t);
    }
    const double sw = std::accumulate(w.begin(), w.end(), 0.0);
    for (auto& a : w) a /= std::max(1e-9, sw);

    int pad = half;
    std::vector<double> xp; xp.reserve(x.size()+2*pad);
    xp.insert(xp.end(), pad, x.front());
    xp.insert(xp.end(), x.begin(), x.end());
    xp.insert(xp.end(), pad, x.back());

    std::vector<double> out; out.reserve(x.size());
    for (size_t i=0;i<x.size();++i) {
        double s=0.0;
        for (int j=0;j<ksz;++j) s += xp[i+j] * w[j];
        out.push_back(s);
    }
    return out;
}

static size_t chooseBestIndex(const std::vector<int>& angles_deg,
                              const std::vector<double>& scores,
                              const Params& p,
                              int step_deg)
{
    if (!p.use_smoothed_peak) {
        return size_t(std::distance(scores.begin(), std::max_element(scores.begin(), scores.end())));
    }

    auto scores_s = gaussianSmooth(scores, p.smooth_sigma_deg, step_deg);
    const double smax = *std::max_element(scores_s.begin(), scores_s.end());
    const double margin = p.peak_margin;

    std::vector<size_t> cand;
    for (size_t i=0;i<scores_s.size();++i)
        if (scores_s[i] >= smax - margin) cand.push_back(i);

    if (cand.size() == 1) return cand[0];

    // Among candidates, choose the one with max RAW score (like your Python)
    size_t idx_raw = cand.front();
    double best = scores[idx_raw];
    for (size_t k : cand) if (scores[k] > best) { best = scores[k]; idx_raw = k; }
    return idx_raw;
}

static double computeKickDirection(const Ctx& baseCtx) {
    Ctx c = baseCtx; // copy (we may write angle_sticky_prev inside)
    c.p.angle_sticky_prev = baseCtx.p.angle_sticky_prev;

    // angle grid
    std::vector<int> a_deg;
    for (int a=c.a_min_deg; a<=c.a_max_deg; a+=std::max(1, c.a_step_deg)) a_deg.push_back(a);
    const size_t N = a_deg.size();

    std::vector<double> scores; scores.reserve(N);
    for (size_t i=0;i<N;++i) {
        const double th = a_deg[i] * M_PI / 180.0;
        scores.push_back(robustScore(c, th));
    }

    const size_t best_idx = chooseBestIndex(a_deg, scores, c.p, std::max(1, c.a_step_deg));
    return a_deg[best_idx] * M_PI / 180.0; // radians
}

} // namespace (scorer)

// ================== BehaviorTree node ==================

NodeStatus CalcKickDirPF::tick() {
    return computeKickDirPFCommon(brain, this, lastExecutionTime);
}
