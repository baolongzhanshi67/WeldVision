#include "robot_reader.h"
#include "base_sync.h"
#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QDateTime>
#include <QElapsedTimer>
#include <QLibrary>
#include <QStringList>
#include <windows.h>
#include <cmath>
#include <cstdio>
#include <limits>

namespace robot {

bool validAddress(const QString &address)
{
    const auto parts=address.split('.');
    if(parts.size()!=4)return false;
    for(const auto &part:parts){
        bool ok=false;
        const uint value=part.toUInt(&ok);
        if(!ok || value>255 || part!=QString::number(value))return false;
    }
    return parts.first().toInt()>0 && parts.first().toInt()<224;
}

QString statusText(quint32 bits)
{
    // SX322009, 4.3.26. The low eight bits can be combined.
    const QStringList names{"上电","暂停","急停","作业运行","机体运动","示教模式","执行模式","远程模式"};
    QStringList active;
    for(int i=0;i<8;++i)if(bits&(1u<<i))active<<names[i];
    if(bits&~255u)active<<QString("其他位 0x%1").arg(bits&~255u,0,16);
    return active.isEmpty()?"无置位状态":active.join(" · ");
}

QString sdkProblem(int code)
{
    switch(code){
    case -1:return "应答超时，请核对控制器地址、端口和网络";
    case -2:return "网络连接断开";
    case -3:return "参数无效，请核对端口和工具号";
    case -4:return "数据校验失败";
    case -5:return "返回数据无效";
    case -6:return "接口库未初始化";
    case -9:return "控制器状态错误";
    case -14:return "远程控制功能未启动";
    case -15:return "当前控制器不支持该接口";
    case -16:return "配置文件打开失败";
    case -21:return "连接 ID 无效";
    case -22:return "授权无效，请核对本机 SiaSunRobot.lic";
    case -25:return "无法加载 SysConfig.xml";
    case -26:return "无法加载 InstConfig.xml";
    case -34:return "新松 SDK 日志初始化失败";
    case -35:return "控制器禁止该操作";
    default:return "请核对控制器版本和 SDK 错误码";
    }
}

QString missingRuntime()
{
    QStringList missing;
    const QDir dir(QCoreApplication::applicationDirPath());
    for(const auto *file:{"RobotSDK.dll","LicenceManager.dll","SysConfig.xml","InstConfig.xml","SiaSunRobot.lic"})
        if(!QFileInfo(dir.filePath(file)).isFile())missing<<file;
    return missing.join("、");
}

namespace {
// Match the x64 Robot_Datatype.h RPY layout. No vendor headers or licence
// material are needed to build the application.
struct Rpy { float px,py,pz,rx,ry,rz; int mWord; };
static_assert(sizeof(Rpy)==28 && sizeof(unsigned)==4 && sizeof(short)==2);
struct Session {
    QLibrary library;
    int (*init)()=nullptr;
    int (*release)()=nullptr;
    int (*open)(const char*,short)=nullptr;
    int (*close)(int)=nullptr;
    int (*status)(unsigned &,int)=nullptr;
    int (*pose)(Rpy*,float*,int,int,int,int)=nullptr;
    int (*currentPose)(Rpy*,float*,int)=nullptr;
    int (*userCoord)(unsigned char,Rpy*,int)=nullptr;
    int (*currentIds)(unsigned char*,unsigned char*,int)=nullptr;
    int (*noap)(float*,float*,float*,float*,float*,int&,int,int,int,int)=nullptr;
    bool initialized=false;
    int id=0;

    template<class T> bool bind(T &fn,const char *name){
        fn=reinterpret_cast<T>(library.resolve(name));
        return fn!=nullptr;
    }
    QString load(){
        const auto missing=missingRuntime();
        if(!missing.isEmpty())return "程序目录缺少 "+missing;
        library.setFileName(QCoreApplication::applicationDirPath()+"/RobotSDK.dll");
        if(!library.load())return "新松库加载失败，请检查 x64 运行库和 VC++ 2013。"+library.errorString();
        if(!bind(init,"RobotInit") || !bind(release,"RobotRelease") ||
           !bind(open,"ConnectUDP") || !bind(close,"Disconnect") ||
           !bind(status,"ReadStatus") || !bind(pose,"ReadPOSE_RPY2"))
            return "新松接口版本不匹配。"+library.errorString();
        bind(noap,"ReadPOSE2"); // Optional for static hand-eye sessions only.
        bind(currentPose,"ReadPOSE_RPY");
        bind(userCoord,"ReadUserCoord_RPY");
        bind(currentIds,"ReadCurToolNumAndCurUserNum");
        return {};
    }
    QString finish(){
        QStringList errors;
        if(id>0){
            const int rc=close(id);
            id=0;
            if(rc)errors<<QString("Disconnect 返回 %1").arg(rc);
        }
        if(initialized){
            const int rc=release();
            initialized=false;
            if(rc)errors<<QString("RobotRelease 返回 %1").arg(rc);
        }
        return errors.join("，");
    }
    ~Session(){finish();}
};

// A separate process keeps a stalled DLL from blocking acquisition or the UI.
// One request at a time. stdin EOF also releases the session if the UI exits.
void reply(const QJsonObject &obj)
{
    const auto bytes=QByteArray("WV_ROBOT ")+QJsonDocument(obj).toJson(QJsonDocument::Compact)+'\n';
    std::fwrite(bytes.constData(),1,size_t(bytes.size()),stdout);
    std::fflush(stdout);
}
QString utc(){return QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs);}
}

int runReader()
{
    SetErrorMode(SEM_FAILCRITICALERRORS|SEM_NOGPFAULTERRORBOX|SEM_NOOPENFILEERRORBOX);
    const auto args=QCoreApplication::arguments();
    const bool check=args.size()==3 && args[2]=="check";
    const auto ip=args.value(2);
    const int port=args.value(3).toInt(),tool=args.value(4).toInt();
    if(!check && (args.size()!=5 || !validAddress(ip) || port<1 || port>65535 || tool<1 || tool>32))return 2;
    Session sdk;
    const auto fail=[](QString message){
        reply({{"kind","error"},{"message",message}});
        return 1;
    };
    const auto error=[&](QString stage,int code){
        return fail(QString("%1 返回 %2，%3").arg(stage).arg(code).arg(sdkProblem(code)));
    };
    const auto problem=sdk.load();
    if(!problem.isEmpty())return fail(problem);
    int rc=sdk.init();
    if(rc)return error("RobotInit",rc);
    sdk.initialized=true;
    if(!check){
        const auto address=ip.toLatin1();
        sdk.id=sdk.open(address.constData(),static_cast<short>(port));
        if(sdk.id<=0)return error("ConnectUDP",sdk.id);
        reply({{"kind","ready"}});
        char command[32];
        while(std::fgets(command,sizeof command,stdin)){
            const auto fields=QByteArray(command).trimmed().split(' ');
            const bool both=fields.first()=="both";
            const bool eye=both||fields.first()=="eye";
            const bool matrix=fields.first()=="matrix"||eye;
            if(!matrix&&fields.first()!="read")break;
            const auto display=fields.size()>1?fields.at(1):QByteArray("base");
            const bool userFrame=display=="frame";
            const bool userTcp=display=="user";
            if(eye&&!userTcp)return fail("手眼采集必须指定用户坐标系号。");
            int userIndex=-1;
            if(userFrame||userTcp){
                bool ok=false;
                if(fields.size()==3)userIndex=fields.at(2).toInt(&ok);
                if(!ok||userIndex<0||userIndex>128)return fail("用户坐标系号应为 0 至 128。");
            }else if(fields.size()>2||(display!="base"&&display!="current"))return fail("未知的显示选项。");
            QElapsedTimer clock;
            clock.start();
            unsigned status=0;
            const auto started=utc();
            rc=sdk.status(status,sdk.id);
            const auto statusTime=utc();
            const auto statusUs=clock.nsecsElapsed()/1000;
            if(rc)return error("ReadStatus",rc);
            Rpy r{};
            r.px=r.py=r.pz=r.rx=r.ry=r.rz=std::numeric_limits<float>::quiet_NaN();
            float axes[6]{};
            const auto poseStart=utc();
            rc=sdk.pose(&r,axes,1,tool,0,sdk.id);
            const auto poseTime=utc();
            const auto totalUs=clock.nsecsElapsed()/1000;
            if(rc)return error("ReadPOSE_RPY2",rc);
            QJsonArray values;
            for(float v:{r.px,r.py,r.pz,r.rx,r.ry,r.rz}){
                if(!std::isfinite(v))return fail("ReadPOSE_RPY2 返回无效位姿");
                values.append(double(v));
            }
            QJsonObject result{{"kind","sample"},{"bits",qint64(status)},{"pose",values},{"mword",r.mWord},
                   {"request",started},{"statusTime",statusTime},{"poseStart",poseStart},{"poseTime",poseTime},
                   {"statusUs",statusUs},{"totalUs",totalUs}};
            if(both){
                // Independent read intervals: never apply the user timestamp to the base matrix.
                QJsonObject base=result;
                float n[3]{},o[3]{},a[3]{},p[3]{},ext[6]{};
                int word=0;
                base["matrixStart"]=utc();
                const auto begin=alignment::nanos();
                const int code=sdk.noap?sdk.noap(n,o,a,p,ext,word,1,tool,0,sdk.id):-15;
                base["matrix_end_ns"]=alignment::nanos();
                base["matrix_begin_ns"]=begin;
                base["matrixEnd"]=utc();
                base["totalUs"]=clock.nsecsElapsed()/1000;
                if(code)base["matrixError"]=QString("ReadPOSE2 返回 %1").arg(code);
                else{
                    QJsonArray rows;
                    for(int i=0;i<3;++i)rows.append(QJsonArray{double(n[i]),double(o[i]),double(a[i]),double(p[i])});
                    rows.append(QJsonArray{0,0,0,1});
                    base["base_from_tool"]=rows;
                }
                result["base_sample"]=base;
            }
            if(matrix){
                // §4.3.15–16. A user-frame query uses the active tool, regardless
                // of TOOLNUM. Verify it around the two independent readings.
                QString fault;
                const auto checkTool=[&]{
                    if(!eye||!fault.isEmpty())return;
                    unsigned char active=0,currentUser=0;
                    const int rc=sdk.currentIds?sdk.currentIds(&active,&currentUser,sdk.id):-15;
                    if(rc)fault=QString("无法核对示教器当前工具号，接口返回 %1。").arg(rc);
                    else if(int(active)!=tool)fault=QString("示教器工具 %1 与软件工具 %2 不一致，请核对。").arg(int(active)).arg(tool);
                    else result["active_tool"]=int(active);
                };
                if(eye){
                    result["matrix_user"]=userIndex;
                    result["display"]="user";
                    result["userIndex"]=userIndex;
                    checkTool();
                    if(fault.isEmpty()){
                        Rpy user{};
                        user.px=user.py=user.pz=user.rx=user.ry=user.rz=std::numeric_limits<float>::quiet_NaN();
                        result["userPoseStart"]=utc();
                        const int rc=sdk.pose(&user,axes,2,tool,userIndex,sdk.id);
                        result["displayTime"]=utc();
                        QJsonArray pose;
                        for(float v:{user.px,user.py,user.pz,user.rx,user.ry,user.rz})
                            if(std::isfinite(v))pose.append(double(v));
                        if(rc)fault=QString("用户系 ReadPOSE_RPY2 返回 %1，请核对用户系号。").arg(rc);
                        else if(pose.size()!=6)fault="用户系工具位姿无效。";
                        else{result["displayValues"]=pose;result["userWord"]=user.mWord;}
                    }
                }
                float n[3]{},o[3]{},a[3]{},p[3]{};
                int word=0;
                result["matrixStart"]=utc();
                const auto queryBegin=alignment::nanos();
                int code=fault.isEmpty()&&sdk.noap?sdk.noap(n,o,a,p,axes,word,eye?2:1,tool,eye?userIndex:0,sdk.id):-15;
                const auto queryEnd=alignment::nanos();
                checkTool();
                result["matrix_begin_ns"]=queryBegin;
                result["matrix_end_ns"]=queryEnd;
                result["matrixEnd"]=utc();
                if(code&&fault.isEmpty())fault=QString("ReadPOSE2 返回 %1，%2").arg(code).arg(sdkProblem(code));
                if(!fault.isEmpty()){
                    result["matrixError"]=fault;
                    if(eye){result.remove("displayValues");result["displayError"]=fault;}
                }else{
                    QJsonArray rows;
                    for(int i=0;i<3;++i)rows.append(QJsonArray{double(n[i]),double(o[i]),double(a[i]),double(p[i])});
                    rows.append(QJsonArray{0,0,0,1});
                    result[eye?"user_from_tool":"base_from_tool"]=rows;
                }
                if(eye)result["totalUs"]=clock.nsecsElapsed()/1000;
            }
            // Display-only queries. Keep base TCP, matrix and their timestamps paired.
            if(!eye&&display!="base"){
                Rpy view{};
                view.px=view.py=view.pz=view.rx=view.ry=view.rz=std::numeric_limits<float>::quiet_NaN();
                float external[6]{};
                const QString api=userFrame?"ReadUserCoord_RPY":userTcp?"ReadPOSE_RPY2":"ReadPOSE_RPY";
                int code=-15;
                if(userFrame){
                    // SX322009 §4.3.51 returns the frame definition, not a TCP sample.
                    if(sdk.userCoord)code=sdk.userCoord(static_cast<unsigned char>(userIndex),&view,sdk.id);
                }else if(userTcp){
                    // §4.3.16: coordinate 2 uses the controller's current tool.
                    code=sdk.pose(&view,external,2,tool,userIndex,sdk.id);
                }else if(sdk.currentPose){
                    code=sdk.currentPose(&view,external,sdk.id);
                }
                result["display"]=QString::fromLatin1(display);
                if(userIndex>=0)result["userIndex"]=userIndex;
                result["displayTime"]=utc();
                QJsonArray params;
                for(float v:{view.px,view.py,view.pz,view.rx,view.ry,view.rz})
                    if(std::isfinite(v))params.append(double(v));
                if(code)result["displayError"]=QString("%1 返回 %2，%3").arg(api).arg(code)
                    .arg(code==-3&&userIndex>=0?QString("请核对用户坐标系号"):sdkProblem(code));
                else if(params.size()!=6)result["displayError"]=api+" 返回无效数据";
                else result["displayValues"]=params;
                result["totalUs"]=clock.nsecsElapsed()/1000;
            }
            reply(result);
        }
    }
    const auto errors=sdk.finish();
    if(!errors.isEmpty())return fail(errors);
    reply({{"kind",check?"checked":"closed"}});
    return 0;
}
} // namespace robot
