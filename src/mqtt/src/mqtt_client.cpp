#include "../include/mqtt/mqtt_client.h"

PlanningData g_truck1;
PlanningData g_truck2;
PlanningData g_truck3;
PlanningData g_truck4;
PlanningData g_truck5;
PlanningData g_truck6;
PlanningData g_truck7;
PlanningData g_truck8;
PlanningData g_truck9;
//const char* PAYLOAD1 = "Hello World!";
//const char* PAYLOAD2 = "Hi there!";
//const char* PAYLOAD3 = "Is anyone listening?";
//const char* PAYLOAD4 = "Someone is always listening.";
//const char* LWT_PAYLOAD = CLIENT_ID + " Quit.";

//
const int	N_RETRY_ATTEMPTS = 5;

// The QoS for sending data
const int QOS = 0;

// How often to sample the "data"
const auto SAMPLE_PERIOD = milliseconds(50);

// How much the "data" needs to change before we publish a new value.
const int DELTA_MS = 100;

// How many to buffer while off-line

const int MAX_BUFFERED_MESSAGES = 2000;
//const int MAX_BUFFERED_MESSAGES = 2000;


// --------------------------------------------------------------------------
// Gets the current time as the number of milliseconds since the epoch:
// like a time_t with ms resolution.

const auto TIMEOUT = seconds(10);

int reconnect_flag = 0;
int connect_success = 0 ;

struct configData cfgID =
{
    CLIENT_ID :  "",
    TRUCK_ID_1 : "",
    TRUCK_ID_2 : "",
    TRUCK_ID_3 : "",
    TRUCK_ID_4 : "",
    TRUCK_ID_5 : "",
    TRUCK_ID_6 : "",
    TRUCK_ID_7 : "",
    TRUCK_ID_8 : "",
    TRUCK_ID_9 : "",
    DIGGER_ID_1 : "",
    DIGGER_ID_2 : "",
    SERVER_ADDRESS : ""
};

struct topicData cfgTopic =
{
    TOPIC1 : "",
    TOPIC2 : "",
    TOPIC3 : "",
    TOPIC4 : "",
    TOPIC5 : "",
    TOPIC6 : "",
    TOPIC7 : "",
    TOPIC8 : "",
    TOPIC9 : "",
    TOPIC10 : "",
    TOPIC11 : "",
    TOPIC12 : "",
    TOPIC13 : "",
    TOPIC14 : "",
    TOPIC15 : "",
    TOPIC16 : "",
    TOPIC17 : "",
    TOPIC18 : "",
    TOPIC19 : "",
    TOPIC20 : "",
    TOPIC21 : "",
    TOPIC22 : "",
    TOPIC23 : "",
    TOPIC24 : "",
    TOPIC25 : "",
    TOPIC26 : "",
    TOPIC27 : "",
    TOPIC28 : "",
    TOPIC29 : "",
    TOPIC30 : "",
    TOPIC31 : "",
    TOPIC32 : "",
    TOPIC33 : "",
    TOPIC34 : "",
    TOPIC35 : "",
    TOPIC36 : "",
    TOPIC37 : "",
    TOPIC38 : "",
    TOPIC39 : "",
    TOPIC40 : "",
    TOPIC41 : "",
    TOPIC42 : "",
    TOPIC43 : "",
    TOPIC44 : "",

    PUBTOPIC1 : "",
    PUBTOPIC2 : "",
    PUBTOPIC3 : "",
    PUBTOPIC4 : "",
    PUBTOPIC5 : "",
    PUBTOPIC6 : "",
    PUBTOPIC7 : "",
    PUBTOPIC8 : "",
    PUBTOPIC9 : "",
    PUBTOPIC10 : "",
    PUBTOPIC11 : "",
    PUBTOPIC12 : "",
    PUBTOPIC13 : "",
    PUBTOPIC14 : "",
    PUBTOPIC15 : "",
    PUBTOPIC16 : "",

};

mqtt_client::mqtt_client()
{
    /*****   A client that just publishes normally doesn't need a persistent
             session or Client ID unless it's using persistence, then the local
             library requires an ID to identify the persistence files.            *****/
    LoadConfig();
    //cout << "address is " << cfgID.SERVER_ADDRESS << endl;

    //mqtt_connect(address);
    mqtt_connect(cfgID.SERVER_ADDRESS);
}

void mqtt_client::mqtt_connect(string address)
{
    cout << "Initializing for server '" << address << "'..." << endl;
    my_logger->info("MQTT,Initialize,for server");
    client = new mqtt::async_client(address, cfgID.CLIENT_ID, INT_MAX);

    // 设置日志回调
    //client.set_logger(mqtt::logger(mqtt::logger::LOG_INFO, log_callback));

    //client.set_debug(true); //启用调试模式
    mqtt::connect_options connOpts;
    //mqtt::will_options will_opts;
    //connOpts.set_user_name(USER_NAME);
    //connOpts.set_password(PASSWORD);
    connOpts.set_keep_alive_interval(60);//设置心跳检测时间间隔为 60 秒。客户端会每隔 60 秒向服务器发送一次心跳消息，以保持连接活跃。
    connOpts.set_clean_session(false);//设置为“清洁会话”模式。如果为true，客户端断开连接后，服务器会清除所有与该客户端相关的会话信息。
    connOpts.set_automatic_reconnect(true);//第一次重连等待时间为3秒
    connOpts.set_automatic_reconnect(3, 24*60*60);//设置重连的最小间隔时间为 3 秒，最大重连间隔时间为24小时（24*60*60秒）。
    //connOpts.set_connect_timeout(30); // 设置更长的连接超时时间

    cb = new callback(*client, connOpts);
    client->set_callback(*cb);

    //connect(cb, &callback::sendMsgToClient, this, &mqtt_client::resolvePubData);
    //connect(cb, &callback::reSub, this, &mqtt_client::mqtt_sub);

    cout << "Initializing  ...OK" << endl;
    //my_logger->info("Initializing ...OK.");

    /***  Start the connection.  Waiting for the connection untill completed. ***/
    try {
      cout << "\nConnecting..." << endl;
      //my_logger->info("Connecting...");
      mqtt::token_ptr conntok = client->connect(connOpts);
      //cout << "Waiting for the connection..." <<conntok<< endl;
      conntok->wait();
      //cout << "connection  ...OK" << endl;
      // 订阅由 callback::connected() 统一处理，避免与 restore_subscriptions() 重复
    }
    catch (const mqtt::exception& exc) {
      std::cerr << "\nERROR: Unable to connect to MQTT server: '"
        << cfgID.SERVER_ADDRESS << "'" << exc << std::endl;  // exc <<
      my_logger->error("MQTT,Cant't Connect,to server");
    }
}

void mqtt_client::mqtt_pub(const std::string& TOPIC, int QOS, const std::string& PAYLOAD){
    //publish msg
    try {
      auto top1 = mqtt::topic(*client, TOPIC, QOS);
      top1.publish(PAYLOAD);
    }
    catch (const mqtt::exception& exc) {
      cerr << "Pub Error" << exc.what() << endl;
      my_logger->error("MQTT,Pub,Error {}", exc.what());
      //return 1;
    }
}

void mqtt_client::mqtt_sub(){
  //client.subscribe(TOPIC1, QOS, nullptr, subListener_);
  //cout << "cb->add_subTopic(TOPIC1, QOS);...start" << endl;
  cb->add_subTopic(cfgTopic.TOPIC1, 2);
  cb->add_subTopic(cfgTopic.TOPIC2, 2);
  cb->add_subTopic(cfgTopic.TOPIC3, 2);
  cb->add_subTopic(cfgTopic.TOPIC4, 0);
  cb->add_subTopic(cfgTopic.TOPIC5, 0);
  cb->add_subTopic(cfgTopic.TOPIC6, 0);
  cb->add_subTopic(cfgTopic.TOPIC7, 0);
  cb->add_subTopic(cfgTopic.TOPIC8, 0);
  cb->add_subTopic(cfgTopic.TOPIC9, 0);
  cb->add_subTopic(cfgTopic.TOPIC10, 0);
  cb->add_subTopic(cfgTopic.TOPIC11, 0);
  cb->add_subTopic(cfgTopic.TOPIC12, 0);
  cb->add_subTopic(cfgTopic.TOPIC13, 0);
  cb->add_subTopic(cfgTopic.TOPIC14, 0);
  cb->add_subTopic(cfgTopic.TOPIC15, 0);
  cb->add_subTopic(cfgTopic.TOPIC16, 0);
  cb->add_subTopic(cfgTopic.TOPIC17, 0);
  cb->add_subTopic(cfgTopic.TOPIC18, 0);
  cb->add_subTopic(cfgTopic.TOPIC19, 0);
  cb->add_subTopic(cfgTopic.TOPIC20, 0);
  cb->add_subTopic(cfgTopic.TOPIC21, 0);
  cb->add_subTopic(cfgTopic.TOPIC22, 0);
  cb->add_subTopic(cfgTopic.TOPIC23, 0);
  cb->add_subTopic(cfgTopic.TOPIC24, 0);
  cb->add_subTopic(cfgTopic.TOPIC25, 0);
  cb->add_subTopic(cfgTopic.TOPIC26, 0);
  cb->add_subTopic(cfgTopic.TOPIC27, 0);
  cb->add_subTopic(cfgTopic.TOPIC28, 0);
  cb->add_subTopic(cfgTopic.TOPIC29, 0);
  cb->add_subTopic(cfgTopic.TOPIC30, 0);
  cb->add_subTopic(cfgTopic.TOPIC31, 0);
  cb->add_subTopic(cfgTopic.TOPIC32, 0);
  cb->add_subTopic(cfgTopic.TOPIC33, 0);
  cb->add_subTopic(cfgTopic.TOPIC34, 0);
  cb->add_subTopic(cfgTopic.TOPIC35, 0);
  cb->add_subTopic(cfgTopic.TOPIC36, 0);
  cb->add_subTopic(cfgTopic.TOPIC37, 0);
  cb->add_subTopic(cfgTopic.TOPIC38, 0);
  cb->add_subTopic(cfgTopic.TOPIC39, 0);
  cb->add_subTopic(cfgTopic.TOPIC40, 0);
  cb->add_subTopic(cfgTopic.TOPIC41, 0);
  cb->add_subTopic(cfgTopic.TOPIC42, 0);
  cb->add_subTopic(cfgTopic.TOPIC43, 0);
  cb->add_subTopic(cfgTopic.TOPIC44, 0);

  //cout << "cb->add_subTopic(TOPIC1, QOS);..." << endl;
//  std::map<string, int>::iterator  iterd = subTopicMap.begin();//iterator迭代器用于遍历std::map容器中的元素。
//  while(iterd != subTopicMap.end()){           //subTopicMap.begin()：返回一个迭代器，指向subTopicMap中的第一个元素。
//    //cb->add_subTopic(iterd->first, iterd->second);
//    iterd++;
//  }
}

void mqtt_client::mqtt_disconnect(){
  // Disconnect
  try {
    std::cout << "\nDisconnecting from the MQTT server..." << std::flush;
    my_logger->warn("MQTT,Disconnect,from the server");
    client->disconnect()->wait();
    std::cout << "OK" << std::endl;
  }
  catch (const mqtt::exception& exc) {
    std::cerr << "disconnect Error" << exc << std::endl;
    my_logger->error("MQTT,Disconnect,Error {}", exc.what());
    //return 1;
  }
}

void mqtt_client::resolvePubData(mqtt::const_message_ptr msg){
  //qRegisterMetaType<mqtt::const_message_ptr>("mqtt::const_message_ptr");
  std::cout << "Message arrived mqtt_client" << std::endl;
  std::cout << "\ttopic: '" << msg->get_topic() << "'" << std::endl;
  std::cout << "\tpayload: '" << msg->to_string() << "'\n" << std::endl;
  //emit mqtt_senddata(msg);

}

void mqtt_client::LoadConfig()
{
    inicpp::IniManager _ini("src/mqtt/config/equipmentID.ini");
    //std::cout << "ID is" <<_ini["ID"]["client"] << std::endl;

    cfgID.CLIENT_ID = _ini["ID"]["client"];
    cfgID.TRUCK_ID_1 = _ini["ID"]["truck_1"];
    cfgID.TRUCK_ID_2 = _ini["ID"]["truck_2"];
    cfgID.TRUCK_ID_3 = _ini["ID"]["truck_3"];
    cfgID.TRUCK_ID_4 = _ini["ID"]["truck_4"];
    cfgID.TRUCK_ID_5 = _ini["ID"]["truck_5"];
    cfgID.TRUCK_ID_6 = _ini["ID"]["truck_6"];
    cfgID.TRUCK_ID_7 = _ini["ID"]["truck_7"];
    cfgID.TRUCK_ID_8 = _ini["ID"]["truck_8"];
    cfgID.TRUCK_ID_9 = _ini["ID"]["truck_9"];
    cfgID.DIGGER_ID_1 = _ini["ID"]["digger_1"];
    cfgID.DIGGER_ID_2 = _ini["ID"]["digger_2"];
    cfgID.SERVER_ADDRESS = _ini["ADDRESS"]["server"];

    //cout << "address is " << _ini["ADDRESS"]["server"];

    cfgTopic.TOPIC1 = "task/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC2 = "command/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC3 = "switch/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC4 = "detour/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC10 = "unload/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC11 = "tempVel/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC12 = "light/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC13 = "horn/miningtruck/" + cfgID.CLIENT_ID;

    cfgTopic.TOPIC5 = "status/miningtruck/" + cfgID.TRUCK_ID_1;
    cfgTopic.TOPIC6 = "status/miningtruck/" + cfgID.TRUCK_ID_2;
    cfgTopic.TOPIC7 = "status/miningtruck/" + cfgID.TRUCK_ID_3;

    cfgTopic.TOPIC8 = "status/excavator/" + cfgID.DIGGER_ID_1;
    cfgTopic.TOPIC9 = "status/excavator/" + cfgID.DIGGER_ID_2;

    cfgTopic.TOPIC14 = "traj/miningtruck/" + cfgID.TRUCK_ID_1;
    cfgTopic.TOPIC15 = "traj/miningtruck/" + cfgID.TRUCK_ID_2;
    cfgTopic.TOPIC16 = "traj/miningtruck/" + cfgID.TRUCK_ID_3;

    cfgTopic.TOPIC17 = "behavior/miningtruck/" + cfgID.TRUCK_ID_1;
    cfgTopic.TOPIC18 = "behavior/miningtruck/" + cfgID.TRUCK_ID_2;
    cfgTopic.TOPIC19 = "behavior/miningtruck/" + cfgID.TRUCK_ID_3;

    cfgTopic.TOPIC20 = "backendreply/miningtruck/" + cfgID.CLIENT_ID;

    cfgTopic.TOPIC21 = "upload/roadFile";
    cfgTopic.TOPIC22 = "upload/gridBoundaryFile";

    cfgTopic.TOPIC23 = "status/miningtruck/" + cfgID.TRUCK_ID_4;
    cfgTopic.TOPIC24 = "status/miningtruck/" + cfgID.TRUCK_ID_5;
    cfgTopic.TOPIC25 = "status/miningtruck/" + cfgID.TRUCK_ID_6;

    cfgTopic.TOPIC26 = "traj/miningtruck/" + cfgID.TRUCK_ID_4;
    cfgTopic.TOPIC27 = "traj/miningtruck/" + cfgID.TRUCK_ID_5;
    cfgTopic.TOPIC28 = "traj/miningtruck/" + cfgID.TRUCK_ID_6;

    cfgTopic.TOPIC29 = "behavior/miningtruck/" + cfgID.TRUCK_ID_4;
    cfgTopic.TOPIC30 = "behavior/miningtruck/" + cfgID.TRUCK_ID_5;
    cfgTopic.TOPIC31 = "behavior/miningtruck/" + cfgID.TRUCK_ID_6;

    cfgTopic.TOPIC32 = "status/miningtruck/" + cfgID.TRUCK_ID_7;
    cfgTopic.TOPIC33 = "status/miningtruck/" + cfgID.TRUCK_ID_8;
    cfgTopic.TOPIC34 = "status/miningtruck/" + cfgID.TRUCK_ID_9;

    cfgTopic.TOPIC35 = "traj/miningtruck/" + cfgID.TRUCK_ID_7;
    cfgTopic.TOPIC36 = "traj/miningtruck/" + cfgID.TRUCK_ID_8;
    cfgTopic.TOPIC37 = "traj/miningtruck/" + cfgID.TRUCK_ID_9;

    cfgTopic.TOPIC38 = "behavior/miningtruck/" + cfgID.TRUCK_ID_7;
    cfgTopic.TOPIC39 = "behavior/miningtruck/" + cfgID.TRUCK_ID_8;
    cfgTopic.TOPIC40 = "behavior/miningtruck/" + cfgID.TRUCK_ID_9;

    cfgTopic.TOPIC41 = "distance/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC42 = "overTaking/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC43 = "paintobstacle/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.TOPIC44 = "loadTask/miningtruck/" + cfgID.CLIENT_ID;


    cfgTopic.PUBTOPIC1 = "status/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC2 = "avoid/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC3 = "ack/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC4 = "equipment/access/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC5 = "reply/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC6 = "traj/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC7 = "addition/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC8 = "behavior/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC9 = "adcu/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC10 = "ic/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC11 = "lcc/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC12 = "obstacle/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC13 = "crossobstacle/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC14 = "mapping/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC15 = "wall/miningtruck/" + cfgID.CLIENT_ID;
    cfgTopic.PUBTOPIC16 = "areaUpdate/miningtruck/" + cfgID.CLIENT_ID;

}
