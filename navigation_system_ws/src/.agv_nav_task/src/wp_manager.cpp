#include <tinyxml.h>                                              // 读写 XML
#include <ros/ros.h>
#include <tf/transform_listener.h>
#include <visualization_msgs/Marker.h>                            // RViz Marker
#include <waterplus_map_tools/Waypoint.h>                         // 航点消息
#include <waterplus_map_tools/GetNumOfWaypoints.h>                // 航点数量服务
#include <waterplus_map_tools/GetWaypointByIndex.h>               // 按索引取航点服务
#include <waterplus_map_tools/GetWaypointByName.h>                // 按名称取航点服务
#include <waterplus_map_tools/SaveWaypoints.h>                    // 保存航点服务
#include <string>

static std::vector<waterplus_map_tools::Waypoint> arWaypoint;     // 普通航点列表
static std::vector<waterplus_map_tools::Waypoint> arCharger;      // 充电桩航点列表
static ros::Publisher marker_pub;                                 // 航点 Marker 发布
static ros::Publisher charger_pub;                                // 充电桩 Marker 发布
static visualization_msgs::Marker marker_waypoints;               // 航点模型 Marker
static visualization_msgs::Marker marker_chargers;                // 充电桩模型 Marker
static visualization_msgs::Marker text_marker;                    // 文字 Marker（显示名字）

bool getNumOfWaypoints(waterplus_map_tools::GetNumOfWaypoints::Request &req,
                       waterplus_map_tools::GetNumOfWaypoints::Response &res)
{
    res.num = arWaypoint.size();                                  // 返回航点数量
    ROS_INFO("Get_num_wp: num_wp = %d", res.num);
    return true;
}

bool getWaypointByIndex(waterplus_map_tools::GetWaypointByIndex::Request &req,
                        waterplus_map_tools::GetWaypointByIndex::Response &res)
{
    int nIndex = req.index;                                       // 请求索引
    int nNumWP = arWaypoint.size();                               // 航点总数
    if(nIndex >= 0 && nIndex < nNumWP)                            // 索引合法
    {
        res.name = arWaypoint[nIndex].name;                       // 返回名字
        res.pose = arWaypoint[nIndex].pose;                       // 返回位姿
        ROS_INFO("Get_wp_index: name = %s", arWaypoint[nIndex].name.c_str());
        return true;
    }
    ROS_WARN("Get_wp_index failed! index=%d num_wp=%d", nIndex, nNumWP); // 越界
    return false;
}

bool getWaypointByName(waterplus_map_tools::GetWaypointByName::Request &req,
                       waterplus_map_tools::GetWaypointByName::Response &res)
{
    std::string reqName = req.name;                               // 请求名称（可模糊）
    for(auto &wp : arWaypoint)
    {
        if(wp.name.find(reqName) != std::string::npos)            // 模糊匹配包含关系
        {
            res.name = wp.name;                                   // 返回匹配到的全名
            res.pose = wp.pose;                                   // 返回位姿
            ROS_INFO("Get_wp_name: name = %s", res.name.c_str());
            return true;
        }
    }
    ROS_WARN("Get_wp_name failed! no waypoint %s", reqName.c_str()); // 找不到
    return false;
}

bool getNumOfChargers(waterplus_map_tools::GetNumOfWaypoints::Request &req,
                      waterplus_map_tools::GetNumOfWaypoints::Response &res)
{
    res.num = arCharger.size();                                   // 返回充电桩数量
    ROS_INFO("Get_num_ch: num_ch = %d", res.num);
    return true;
}

bool getChargerByIndex(waterplus_map_tools::GetWaypointByIndex::Request &req,
                       waterplus_map_tools::GetWaypointByIndex::Response &res)
{
    int nIndex = req.index;                                       // 请求索引
    int nNumCh = arCharger.size();                                // 充电桩总数
    if(nIndex >= 0 && nIndex < nNumCh)
    {
        res.name = arCharger[nIndex].name;                        // 返回名字
        res.pose = arCharger[nIndex].pose;                        // 返回位姿
        ROS_INFO("Get_ch_index: name = %s", arCharger[nIndex].name.c_str());
        return true;
    }
    ROS_WARN("Get_ch_index failed! index=%d num_ch=%d", nIndex, nNumCh);
    return false;
}

bool getChargerByName(waterplus_map_tools::GetWaypointByName::Request &req,
                      waterplus_map_tools::GetWaypointByName::Response &res)
{
    std::string reqName = req.name;                               // 请求名称（可模糊）
    for(auto &ch : arCharger)
    {
        if(ch.name.find(reqName) != std::string::npos)
        {
            res.name = ch.name;                                   // 返回匹配到的全名
            res.pose = ch.pose;                                   // 返回位姿
            ROS_INFO("Get_charger_name: name = %s", res.name.c_str());
            return true;
        }
    }
    ROS_WARN("Get_charger_name failed! no charger %s", reqName.c_str());
    return false;
}

bool SaveWaypointsToFile(std::string inFilename);                 // 保存函数声明
bool saveWaypoints(waterplus_map_tools::SaveWaypoints::Request &req,
                   waterplus_map_tools::SaveWaypoints::Response &res)
{
    return SaveWaypointsToFile(req.filename);                      // 保存到指定文件
}

std::string Flt2Str(float inVal)                                  // float 转 string（写 XML 用）
{
    std::ostringstream ss; ss << inVal; return ss.str();
}

std::string Int2Str(int inVal)                                    // int 转 string（本文件基本没用到）
{
    std::ostringstream ss; ss << inVal; return ss.str();
}

bool SaveWaypointsToFile(std::string inFilename)
{
    TiXmlDocument *docSave = new TiXmlDocument();                  // 创建 XML 文档
    TiXmlElement *RootElement = new TiXmlElement("Waterplus");     // 根节点
    docSave->LinkEndChild(RootElement);

    for(auto &wp : arWaypoint)                                     // 写入普通航点列表
    {
        TiXmlElement *e = new TiXmlElement("Waypoint");
        e->InsertEndChild(TiXmlElement("Name"))->InsertEndChild(TiXmlText(wp.name));
        e->InsertEndChild(TiXmlElement("Pos_x"))->InsertEndChild(TiXmlText(Flt2Str(wp.pose.position.x)));
        e->InsertEndChild(TiXmlElement("Pos_y"))->InsertEndChild(TiXmlText(Flt2Str(wp.pose.position.y)));
        e->InsertEndChild(TiXmlElement("Pos_z"))->InsertEndChild(TiXmlText(Flt2Str(wp.pose.position.z)));
        e->InsertEndChild(TiXmlElement("Ori_x"))->InsertEndChild(TiXmlText(Flt2Str(wp.pose.orientation.x)));
        e->InsertEndChild(TiXmlElement("Ori_y"))->InsertEndChild(TiXmlText(Flt2Str(wp.pose.orientation.y)));
        e->InsertEndChild(TiXmlElement("Ori_z"))->InsertEndChild(TiXmlText(Flt2Str(wp.pose.orientation.z)));
        e->InsertEndChild(TiXmlElement("Ori_w"))->InsertEndChild(TiXmlText(Flt2Str(wp.pose.orientation.w)));
        RootElement->InsertEndChild(*e);
    }

    for(auto &ch : arCharger)                                      // 写入充电桩列表
    {
        TiXmlElement *e = new TiXmlElement("Charger");
        e->InsertEndChild(TiXmlElement("Name"))->InsertEndChild(TiXmlText(ch.name));
        e->InsertEndChild(TiXmlElement("Pos_x"))->InsertEndChild(TiXmlText(Flt2Str(ch.pose.position.x)));
        e->InsertEndChild(TiXmlElement("Pos_y"))->InsertEndChild(TiXmlText(Flt2Str(ch.pose.position.y)));
        e->InsertEndChild(TiXmlElement("Pos_z"))->InsertEndChild(TiXmlText(Flt2Str(ch.pose.position.z)));
        e->InsertEndChild(TiXmlElement("Ori_x"))->InsertEndChild(TiXmlText(Flt2Str(ch.pose.orientation.x)));
        e->InsertEndChild(TiXmlElement("Ori_y"))->InsertEndChild(TiXmlText(Flt2Str(ch.pose.orientation.y)));
        e->InsertEndChild(TiXmlElement("Ori_z"))->InsertEndChild(TiXmlText(Flt2Str(ch.pose.orientation.z)));
        e->InsertEndChild(TiXmlElement("Ori_w"))->InsertEndChild(TiXmlText(Flt2Str(ch.pose.orientation.w)));
        RootElement->InsertEndChild(*e);
    }

    bool ok = docSave->SaveFile(inFilename);                       // 保存到文件
    ROS_INFO("%s filename=%s", ok ? "Saved waypoints!" : "Save failed!", inFilename.c_str());
    return ok;
}

bool LoadWaypointsFromFile(std::string inFilename)
{
    TiXmlDocument docLoad(inFilename);                             // 打开 XML 文件
    if(!docLoad.LoadFile()) { ROS_WARN("Load failed: %s", inFilename.c_str()); return false; } // 读取失败直接返回

    waterplus_map_tools::Waypoint newWayPoint;                     // 临时航点对象（复用填充）
    TiXmlElement* RootElement = docLoad.RootElement();             // 根节点

    // 遍历 <Waypoint> 节点，读取普通航点
    for(TiXmlNode* item = RootElement->FirstChild("Waypoint"); item; item = item->NextSibling("Waypoint"))
    {
        TiXmlNode* child = item->FirstChild();                     // Name 节点
        newWayPoint.name = std::string(child->ToElement()->GetText());         // 读取名称
        child = item->IterateChildren(child); newWayPoint.pose.position.x = std::atof(child->ToElement()->GetText()); // 读取位置 x
        child = item->IterateChildren(child); newWayPoint.pose.position.y = std::atof(child->ToElement()->GetText()); // 读取位置 y
        child = item->IterateChildren(child); newWayPoint.pose.position.z = std::atof(child->ToElement()->GetText()); // 读取位置 z
        child = item->IterateChildren(child); newWayPoint.pose.orientation.x = std::atof(child->ToElement()->GetText()); // 读取姿态 x
        child = item->IterateChildren(child); newWayPoint.pose.orientation.y = std::atof(child->ToElement()->GetText()); // 读取姿态 y
        child = item->IterateChildren(child); newWayPoint.pose.orientation.z = std::atof(child->ToElement()->GetText()); // 读取姿态 z
        child = item->IterateChildren(child); newWayPoint.pose.orientation.w = std::atof(child->ToElement()->GetText()); // 读取姿态 w
        arWaypoint.push_back(newWayPoint);                         // 加入普通航点列表
    }

    // 遍历 <Charger> 节点，读取充电桩航点
    for(TiXmlNode* item = RootElement->FirstChild("Charger"); item; item = item->NextSibling("Charger"))
    {
        TiXmlNode* child = item->FirstChild();                     // Name 节点
        newWayPoint.name = std::string(child->ToElement()->GetText());        // 读取名称
        child = item->IterateChildren(child); newWayPoint.pose.position.x = std::atof(child->ToElement()->GetText()); // 读取位置 x
        child = item->IterateChildren(child); newWayPoint.pose.position.y = std::atof(child->ToElement()->GetText()); // 读取位置 y
        child = item->IterateChildren(child); newWayPoint.pose.position.z = std::atof(child->ToElement()->GetText()); // 读取位置 z
        child = item->IterateChildren(child); newWayPoint.pose.orientation.x = std::atof(child->ToElement()->GetText()); // 读取姿态 x
        child = item->IterateChildren(child); newWayPoint.pose.orientation.y = std::atof(child->ToElement()->GetText()); // 读取姿态 y
        child = item->IterateChildren(child); newWayPoint.pose.orientation.z = std::atof(child->ToElement()->GetText()); // 读取姿态 z
        child = item->IterateChildren(child); newWayPoint.pose.orientation.w = std::atof(child->ToElement()->GetText()); // 读取姿态 w
        arCharger.push_back(newWayPoint);                          // 加入充电桩列表
    }
    return true;
}

void Init_Marker()
{
    marker_waypoints.header.frame_id = "map";                      // Marker 坐标系
    marker_waypoints.ns = "marker_waypoints";                      // Marker 命名空间
    marker_waypoints.action = visualization_msgs::Marker::ADD;     // 添加/更新
    marker_waypoints.type = visualization_msgs::Marker::MESH_RESOURCE; // 网格模型
    marker_waypoints.mesh_resource = "package://agv_nav_task/meshes/waypoint.dae"; // 航点模型
    marker_waypoints.scale.x = marker_waypoints.scale.y = marker_waypoints.scale.z = 1;
    marker_waypoints.color.r = 1.0; marker_waypoints.color.g = 0.0; marker_waypoints.color.b = 1.0; marker_waypoints.color.a = 1.0; // 紫色

    marker_chargers.header.frame_id = "map";
    marker_chargers.ns = "marker_waypoints";
    marker_chargers.action = visualization_msgs::Marker::ADD;
    marker_chargers.type = visualization_msgs::Marker::MESH_RESOURCE;
    marker_chargers.mesh_resource = "package://agv_nav_task/meshes/charger.dae"; // 充电桩模型
    marker_chargers.scale.x = marker_chargers.scale.y = marker_chargers.scale.z = 1;
    marker_chargers.color.r = 0.5; marker_chargers.color.g = 0.0; marker_chargers.color.b = 1.0; marker_chargers.color.a = 1.0;
}

void DrawTextMarker(ros::Publisher* inPub, std::string inText, int inID, float inScale,
                    float inX, float inY, float inZ, float inR, float inG, float inB);   // 文字 Marker 声明

void PublishWaypointsMarker()
{
    for(int i=0; i<arWaypoint.size(); i++)                         // 发布普通航点模型+名字
    {
        marker_waypoints.id = i;                                   // 每个航点一个 id
        marker_waypoints.pose.position.x = arWaypoint[i].pose.position.x;
        marker_waypoints.pose.position.y = arWaypoint[i].pose.position.y;
        marker_waypoints.pose.position.z = -0.01;                  // 略低一点避免漂浮
        marker_waypoints.pose.orientation = arWaypoint[i].pose.orientation;
        marker_pub.publish(marker_waypoints);

        DrawTextMarker(&marker_pub, arWaypoint[i].name, i, 0.2,
                       arWaypoint[i].pose.position.x, arWaypoint[i].pose.position.y, 0.55, 1.0, 0.0, 0.0); // 红字显示名字
    }

    for(int i=0; i<arCharger.size(); i++)                          // 发布充电桩模型+名字
    {
        marker_chargers.id = i;
        marker_chargers.pose.position.x = arCharger[i].pose.position.x;
        marker_chargers.pose.position.y = arCharger[i].pose.position.y;
        marker_chargers.pose.position.z = -0.01;
        marker_chargers.pose.orientation = arCharger[i].pose.orientation;
        charger_pub.publish(marker_chargers);

        DrawTextMarker(&charger_pub, arCharger[i].name, i, 0.2,
                       arCharger[i].pose.position.x, arCharger[i].pose.position.y, 0.35, 1.0, 0.0, 0.0);
    }
}

void DrawTextMarker(ros::Publisher* inPub, std::string inText, int inID, float inScale,
                    float inX, float inY, float inZ, float inR, float inG, float inB)
{
    text_marker.header.frame_id = "map";                           // 文字 Marker 坐标系
    text_marker.ns = "text";                                       // 命名空间
    text_marker.action = visualization_msgs::Marker::ADD;
    text_marker.id = inID;                                         // 与航点 id 对应
    text_marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING; // 永远朝向相机
    text_marker.scale.z = inScale;                                 // 字体大小
    text_marker.color.r = inR; text_marker.color.g = inG; text_marker.color.b = inB; text_marker.color.a = 1.0;
    text_marker.pose.position.x = inX; text_marker.pose.position.y = inY; text_marker.pose.position.z = inZ; // 文字位置
    text_marker.pose.orientation = tf::createQuaternionMsgFromYaw(1.0); // 给个朝向（无实际意义）
    text_marker.text = inText;                                     // 显示内容
    inPub->publish(text_marker);                                   // 发布文字 marker
}

void AddWayPointCallback(const waterplus_map_tools::Waypoint::ConstPtr& wp)
{
    arWaypoint.push_back(*wp);                                     // 收到新增航点就加入列表
    ROS_INFO("Add_waypoint: %s", wp->name.c_str());
}

void AddChargerCallback(const waterplus_map_tools::Waypoint::ConstPtr& wp)
{
    arCharger.push_back(*wp);                                      // 收到新增充电桩就加入列表
    ROS_INFO("Add_charger: %s", wp->name.c_str());
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "wp_waypoint_manager");                  // 节点：航点管理器（提供服务+显示 marker）

    std::string strLoadFile;                                       // 默认航点文件路径
    char const* home = getenv("HOME"); strLoadFile = home; strLoadFile += "/waypoints.xml";

    ros::NodeHandle n_param("~");                                  // 私有参数句柄
    std::string strParamFile; n_param.param<std::string>("load", strParamFile, ""); // 读取 ~load 参数
    if(strParamFile.length() > 0) strLoadFile = strParamFile;      // 如果指定了参数文件则覆盖默认

    if(strLoadFile.length() > 0) { ROS_INFO("Load waypoints: %s", strLoadFile.c_str()); LoadWaypointsFromFile(strLoadFile); } // 启动时加载
    else ROS_WARN("strLoadFile is empty. Failed to load waypoints!");

    ros::NodeHandle nh;
    marker_pub  = nh.advertise<visualization_msgs::Marker>("waypoints_marker", 100); // RViz 显示航点模型
    charger_pub = nh.advertise<visualization_msgs::Marker>("chargers_marker", 100);  // RViz 显示充电桩模型
    Init_Marker();                                                // 初始化 marker 外观

    ros::Subscriber add_waypoint_sub = nh.subscribe("waterplus/add_waypoint", 10, &AddWayPointCallback); // 接收新增航点
    ros::Subscriber add_charger_sub  = nh.subscribe("waterplus/add_charger", 10, &AddChargerCallback);   // 接收新增充电桩

    nh.advertiseService("waterplus/get_num_waypoint",    getNumOfWaypoints); // 提供：航点数量
    nh.advertiseService("waterplus/get_waypoint_index",  getWaypointByIndex);// 提供：索引查航点
    nh.advertiseService("waterplus/get_waypoint_name",   getWaypointByName); // 提供：名称查航点（wp_navi_server 用）
    nh.advertiseService("waterplus/save_waypoints",      saveWaypoints);     // 提供：保存航点到 XML

    nh.advertiseService("waterplus/get_num_charger",     getNumOfChargers);  // 提供：充电桩数量
    nh.advertiseService("waterplus/get_charger_index",   getChargerByIndex); // 提供：索引查充电桩
    nh.advertiseService("waterplus/get_charger_name",    getChargerByName);  // 提供：名称查充电桩

    ros::Rate r(10);
    while(ros::ok())
    {
        PublishWaypointsMarker();                                   // 循环发布 marker（让 RViz 一直看到）
        ros::spinOnce();                                            // 处理订阅/服务回调
        r.sleep();
    }
    return 0;
}
