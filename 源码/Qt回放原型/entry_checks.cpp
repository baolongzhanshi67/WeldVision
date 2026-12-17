#include "replay_data.h"
#include "plane_fit.h"
#include "laser_regions.h"
#include "tracking_report.h"
#include <QTemporaryDir>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QTextStream>
#include <QTemporaryFile>
#include <array>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

static void require(bool ok, const char *what)
{
    if (!ok) {
        QTextStream(stderr) << what << Qt::endl;
        std::exit(1);
    }
}

static void testPlane()
{
    // A known board and one projected stripe from the plane X + 0.1 Z = 45 mm.
    CameraCalibration camera{};
    camera.width=960;camera.height=720;
    camera.intrinsic={1200,0,480,0,1200,360,0,0,1};
    QTemporaryDir folder;
    require(folder.isValid(),"temporary calibration path");
    const auto generate=[&](int i,int z) {
        cv::Mat board(720,960,CV_8U,cv::Scalar(180));
        int cell=1200*20/z;
        for(int row=0;row<9;row++)for(int col=0;col<12;col++)
            cv::rectangle(board,{480+(col-6)*cell,360+row*cell-9*cell/2,cell,cell},
                          cv::Scalar((row+col)%2?180:20),cv::FILLED);
        for(int on:{0,1}){
            const int u=cvRound(480+1200*(45./z-.1));
            if(on)cv::line(board,{u,10},{u,705},cv::Scalar(255),3);
            std::vector<uchar> data;
            cv::imencode(".bmp",board,data);
            QFile file(folder.filePath(QString::number(i)+(on?"_on.bmp":"_off.bmp")));
            require(file.open(QIODevice::WriteOnly)&&file.write(reinterpret_cast<const char*>(data.data()),data.size())==qint64(data.size()),"pair write");
        }
    };
    int i=0;
    for(int z:{375,400,500,600})generate(++i,z);
    const auto r=fitLightPlane(folder.path(),camera,{11,8},20);
    QTextStream(stdout)<<"Known plane "<<r.plane[0]<<" "<<r.plane[1]<<" "<<r.plane[2]<<" "<<r.plane[3]<<" residual="<<r.rms<<" heldOut="<<r.heldOutMax<<Qt::endl;
    require(r.heldOutMax<.2 && std::abs(r.plane[0]-.995)<.01 && std::abs(r.plane[3]+44.78)<1,"known plane");
    camera.plane=r.plane;
    auto p=projectLaserPixel(camera,{495,360});
    require(p && std::abs(p->z-400)<2,"known depth");
    // One stripe center lies half-way between pixels. Check projection with raster rounding too.
    generate(3,480);
    const auto rounded=fitLightPlane(folder.path(),camera,{11,8},20);
    camera.plane=rounded.plane;
    auto projected=projectLaserPixel(camera,{495,360});
    require(rounded.heldOutMax<.5 && projected && std::abs(projected->z-400)<2,"quantized pair set");
    QTextStream(stdout)<<"Raster holdout RMS "<<rounded.heldOutMax<<" z="<<projected->z<<Qt::endl;
    for(int j=1;j<=4;j++)generate(j,400);
    bool rejected=false;
    try {fitLightPlane(folder.path(),camera,{11,8},20);}
    catch(const std::exception&){rejected=true;}
    require(rejected,"reject identical board depth");
    QTextStream(stdout)<<"Synthetic plane RMS="<<r.rms<<" holdout="<<r.heldOutMax<<" reconstructed z="<<p->z<<Qt::endl;
}

// Reposition real pixels inside a same-size test frame. No depth model and
// no interpolation: this test only establishes recovery from image displacement.
static void testMovingRegions(const cv::Mat &image,const weld::RegionProposal &p)
{
    using namespace weld;
    const auto shifted=[&](int dx,int dy) {
        cv::Mat out=cv::Mat::zeros(image.size(),image.type());
        const auto target=cv::Rect(dx,dy,image.cols,image.rows)&cv::Rect(0,0,image.cols,image.rows);
        image(target-cv::Point(dx,dy)).copyTo(out(target));
        return out;
    };
    const auto moved=shifted(-550,410);
    int tested=0;
    for(bool start:{false,true}) for(int side:{0,1}){
        LaserTracker tracker;
        const auto push=[&](const cv::Mat &im, int frame) {
            return tracker.push(im,p.boxes[side],p.boxes[1-side],true,frame*.1,start);
        };
        const auto checkPoint=[&](const TrackingSample &r,int i,int dx,int dy){
            require(r.fit.point && std::abs(r.fit.point->u-p.joints[i].u-dx)<1 &&
                    std::abs(r.fit.point->v-p.joints[i].v-dy)<1,"displacement or line identity");
            require(r.fit.point->u>=r.searched.firstColumn && r.fit.point->u<r.searched.endColumn &&
                    r.fit.point->v>=r.searched.firstRow && r.fit.point->v<r.searched.endRow,"full frame coordinates");
        };
        for(int n=1;n<=3;n++)require(push(image,n).primary.stable==(n==3),"base confirmation");
        for(int n=4;n<=6;n++){
            const auto sample=push(moved,n);
            require(sample.other && std::string(sample.regions)=="outside","recovery outside saved boxes");
            require(sample.primary.stable==(n==6) && sample.other->stable==(n==6),"jump clears stability");
            checkPoint(sample.primary,side,-550,410);
            checkPoint(*sample.other,1-side,-550,410);
            ++tested;
        }
        cv::Mat only=moved.clone();
        only.colRange(0,830).setTo(0);
        const auto held=push(only,7);
        const bool independent=side==1;
        require(held.other && !held.other->fit.point && held.primary.fit.point.has_value()==independent,
                "only the assigned stripe may remain visible");
        if(start)require(std::string(held.regions)=="start_only","start-only label");
        else require(std::string(held.regions)==(independent?"track_only":"hold") && held.primary.stable==independent,"tail tracking after displacement");
        for(int n=8;n<=10;n++){
            const auto sample=push(moved,n);
            require(sample.primary.stable==(independent || n==10),"reacquire after loss");
        }
        if (!start && !side) {
            for(int n=11;n<=30;++n){
                const auto sample=push(shifted(-550+5*(n-10),410+3*(n-10)),n);
                require(sample.primary.stable && sample.other->stable,"continuous follow");
                checkPoint(sample.primary,0,-550+5*(n-10),410+3*(n-10));
            }
        }
    }
    for(int side:{0,1}){
        // Supply a real fold on one side only. The line at the other side
        // never reaches the workpiece during this simulated scan.
        cv::Mat only=image.clone();
        const int split=p.boxes[0].endColumn;
        if(side==0)only.colRange(split,image.cols).setTo(0);
        else only.colRange(0,split).setTo(0);
        LaserTracker tail;
        cv::Mat wrong=image.clone();
        if(side==0)wrong.colRange(0,split).setTo(0);
        else wrong.colRange(split,image.cols).setTo(0);
        for(int n=1;n<=25;++n){
            const auto r=tail.push(n<=3?image:n<=15?only:n<=22?wrong:only,
                                   p.boxes[side],p.boxes[1-side],true,n*.1);
            require(r.primary.stable==((n>=3 && n<=15) || n==25),"tail stability and reacquisition");
            require(std::string(r.primary.event)!="end_review","auxiliary loss is not an endpoint");
            if(n>=4 && n<=15)require(std::string(r.regions)=="track_only" &&
                std::abs(r.primary.fit.point->u-p.joints[side].u)<1,"tail identity");
            if(n>=16 && n<=22)require(!r.primary.fit.point,"wrong side produced a point");
        }
        QTextStream(stdout)<<"Tracking side "<<side<<" 12/12 solo stable, 7/7 wrong side rejected, reacquired after 3"<<Qt::endl;
        for(bool swap:{false,true}){
            LaserTracker run;
            AutoEntryDetector entry;
            const int role=swap ? 1-side : side;
            const auto &roi=p.boxes[role];
            cv::Mat background=cv::Mat::zeros(image.size(),image.type());
            const int x=(roi.firstColumn+roi.endColumn)/2;
            cv::line(background,{x,0},{x,image.rows-1},cv::Scalar(150),5);
            for(int n=1;n<=8;++n){
                const auto s=run.push(n<=5?background:only,roi,p.boxes[1-role],true,n*.1,true);
                const auto &fit=s.primary.fit;
                require(std::string(s.regions)=="start_only","one stripe start detector");
                if(swap)require(!fit.point,"trailing stripe cannot supply the start");
                entry.push({n,n*.1,fit.point},std::string(fit.reason)=="no_supported_two_branch_joint");
            }
            const auto r=entry.result();
            if (swap) require(!r.candidate,"false start from trailing stripe");
            else require(r.candidate && r.candidate->sequence==6 && r.confirmationSequence==8,"leading stripe alone can confirm");
        }
    }
    QTextStream(stdout)<<"Left/right solo start 6/8, wrong line rejected"<<Qt::endl;
    LaserTracker distance;
    for(int n=0;n<=40;n++){
        const int d=n*5;
        cv::Mat pair=cv::Mat::zeros(image.size(),image.type());
        // Two upper stripes move towards each other, changing the separation by 400 px.
        const int split=1430;
        image.colRange(0,split-d).copyTo(pair.colRange(d,split));
        image.colRange(split+d,image.cols).copyTo(pair.colRange(split,image.cols-d));
        const auto sample=distance.push(pair,p.boxes[1],p.boxes[0],true,.1*n);
        require(sample.other && sample.primary.fit.point && sample.other->fit.point &&
                std::abs(sample.primary.fit.point->u-p.joints[1].u+d)<1 &&
                std::abs(sample.other->fit.point->u-p.joints[0].u-d)<1,"moving separation");
        require(sample.primary.stable==(n>=2) && sample.other->stable==(n>=2),"changing separation continuity");
    }
    for(int i=1;i<=7;i++){
        const auto lost=distance.push(cv::Mat::zeros(image.size(),image.type()),p.boxes[1],p.boxes[0],true,4+.1*i);
        require(!lost.primary.stable && !lost.primary.fit.point && std::string(lost.primary.event)!="end_review","hold is not an endpoint");
    }
    QTextStream(stdout)<<"Variable spacing: 41 frames, 400 px change OK"<<Qt::endl;
    QTextStream(stdout)<<"Displacement -550/+410: "<<tested<<" role and mode cases plus 20 moving frames OK"<<Qt::endl;
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    QTextStream log(stdout);
    using namespace weld;
    testPlane();
    require(proposeLaserRegions(cv::Mat::zeros(720,1024,CV_8U)).status==RegionStatus::Missing,"blank region search");
    cv::Mat bars(720,1280,CV_8U,cv::Scalar(0));
    for(int x:{300,850})cv::line(bars,{x,0},{x,400},cv::Scalar(210),9);
    require(proposeLaserRegions(bars).status==RegionStatus::Unverified,"two straight reflections");
    cv::line(bars,{650,0},{650,400},cv::Scalar(210),9);
    require(proposeLaserRegions(bars).status==RegionStatus::Ambiguous,"three bright lines");
    const FitOptions box{0,440,0,24,0,520};
    cv::Mat left(440,520,CV_8U,cv::Scalar(0));
    cv::line(left,{260,0},{260,200},cv::Scalar(220),5);
    auto right=left.clone();
    cv::line(left,{260,200},{55,439},cv::Scalar(220),5);
    cv::line(right,{260,200},{465,439},cv::Scalar(220),5);
    cv::Mat fork;
    cv::max(left,right,fork);
    const auto conflict=detectJoint(fork,box);
    require(!conflict.point && std::string(conflict.reason)=="ambiguous_direction","fork must be ambiguous");
    AdaptiveTracker line;
    require(!line.push(left,box,true,.1).stable && !line.push(right,box,true,.2).stable
             && !line.push(left,box,true,.3).stable,"mixed directions cannot confirm");
    for(int n=4;n<=6;n++){
        const auto r=line.push(left,box,true,n*.1);
        require(r.stable==(n==6) && r.fit.lockedDirection==(n==6?-1:0),"left lock after three");
    }
    require(!line.push(right,box,true,.7).fit.point,"do not switch to reflection");
    require(!line.push(cv::Mat::zeros(left.size(),CV_8U),box,true,.8).fit.point,"blank");
    AdaptiveTracker nextScan;
    for(int n=1;n<=3;n++) {
        const auto r=nextScan.push(right,box,true,n*.1,false);
        require(r.fit.lockedDirection==(n==3?1:0),"start scan independent lock");
    }
    const auto test = [](std::string pattern, int gap = -1, double duration = 0) {
        AutoEntryDetector d;
        int n = 0;
        for (char c : pattern) {
            ++n;
            std::optional<PixelPoint> point;
            if (c == '+' || c == 'x')
                point = PixelPoint{c == '+' ? 10.0 : 40.0, 10};
            if (c == '^' || c == 'v') point = PixelPoint{10, c == '^' ? 22.0 : -2.0};
            d.push({n == gap ? n+1 : n, 0.1*n, point, duration}, c == '.');
        }
        return d.result();
    };
    const auto entered = test(".....+++");
    require(entered.mode==EntryMode::Appearance && entered.confirmationSequence==8,"appearance");
    for(auto pattern:{"+++^^^","+++vvv","+++..^^^"}){
        const auto moved=test(pattern);
        require(moved.mode==EntryMode::Shift && moved.candidate &&
                moved.candidate->sequence+2==moved.confirmationSequence,"position change");
    }
    require(test("+++.....^^^").mode==EntryMode::Shift && !test("+++.....^^^").candidate,"no re-entry after loss");
    require(test("+++^^^",5).status==EntryStatus::Discontinuous,"shift frame gap");
    require(!test("+++^^").candidate && !test("-----+++").candidate,"insufficient evidence");
    require(!test("+++^^^",-1,1.0).candidate, "late shift");
    for (auto pattern : {"............","+++++++++","+.....++++",".....+....++++","....+++","-----+++",".....x+x++++"})
        require(!test(pattern).candidate, pattern);
    require(!test(".....++++",7).candidate, "frame gap");
    require(!test(".....++++",-1,0.8).candidate, "processing timeout");
    require(!test(std::string(48,'.')+"+++").candidate, "late confirmation");
    require(test(std::string(47,'.')+"+++").candidate.has_value(), "deadline inclusive");
    TrackGate gate;
    const PixelPoint p{10,10};
    require(!gate.push(p,true,.1) && !gate.push(p,true,.2) && gate.push(p,true,.3), "three frames");
    require(!gate.push({},true,.4) && !gate.push(p,true,.5) && !gate.push(p,true,.6), "lost track");
    require(!gate.push(p,false,.7) && !gate.push(p,true,.8) && !gate.push(p,true,1.2), "missing id or time gap");
    require(!gate.push(p,true,1.3) && !gate.push(PixelPoint{10,19},true,1.4), "jump");
    QTemporaryFile motion;
    require(motion.open(),"temporary motion csv");
    motion.write("index,frame_id,elapsed_s,event,u_px,v_px,region_mode,left,top,right,bottom,aux_left,aux_top,aux_right,aux_bottom\n"
                 "1,7,0.1,track_stable,200,151,outside,50,80,300,500,301,100,700,510\n");
    motion.close();
    const auto dynamicBox=loadRecordedAnalysis(motion.fileName()).first().toObject();
    require(dynamicBox["region_mode"]=="outside" && dynamicBox["left"].toInt()==50 &&
            dynamicBox["aux_bottom"].toInt()==510,"recorded dynamic box");
    QTemporaryFile locked;
    require(locked.open(),"temporary direction csv");
    locked.write("index,frame_id,elapsed_s,event,u_px,v_px,locked_direction,aux_locked_direction\n"
                 "1,7,0.1,track_stable,200,151,-1,1\n");
    locked.close();
    auto parsed=loadRecordedAnalysis(locked.fileName()).first().toObject();
    require(parsed["locked_direction"].toInt()==-1 && parsed["aux_locked_direction"].toInt()==1,"saved directions");
    QTemporaryFile file;
    require(file.open(), "temporary csv");
    file.write("index,frame_id,elapsed_s,event,u_px,v_px,track_stable\n"
               "1,17,0.1,track_pending,1,2,0\n2,18,0.2,track_pending,1,2,0\n3,19,0.3,manual_end,1,2,1\n");
    file.close();
    const auto csv = loadRecordedAnalysis(file.fileName());
    require(csv.size()==3 && csv[2].toObject()["track_stable"].toBool() &&
            !csv[1].toObject()["track_stable"].toBool(true), "independent tracking marker");
    TrackContinuity loss;
    const auto push = [&loss](int i,bool hit,bool steady,bool adjacent=true) {
        return QString::fromLatin1(loss.push(hit,steady,adjacent,i*.1));
    };
    for(int i=1;i<9;++i) require(push(i,false,false).isEmpty(),"no false end before entry");
    push(9,true,true);
    require(push(10,false,false)=="lost","loss starts");
    for(int i=11;i<14;++i)require(push(i,false,false).isEmpty(),"short loss");
    require(push(14,false,false,false)=="frame_gap","drop cancels loss count");
    for(int i=15;i<22;++i)require(push(i,false,false).isEmpty(),"no candidate across frame gap");
    push(22,true,false);push(23,true,false);
    require(push(24,true,true)=="reacquired","confirmed recovery");
    for(int i=25;i<29;++i)push(i,false,false);
    require(push(29,false,false)=="end_review" && push(30,false,false).isEmpty(),"single end review");
    log << "Synthetic checks passed" << Qt::endl;
    if (argc < 2)
        return 0;
    QDir root(app.arguments().at(1));
    int cases = 0;
    int dualFrames=0, singleFrames=0;
    for (const auto &name : root.entryList({"20261211_*"}, QDir::Dirs | QDir::NoDotAndDotDot)) {
        const auto folder = root.filePath(name);
        const bool dualRecording=name.contains("_171544_") || name.contains("_184356_");
        const auto images=QDir(folder).exists("frames.csv")?loadRecordedFrames(folder):std::vector<RecordedFrame>{};
        RegionProposal initial;
        for(const auto &frame:images){
            QFile file(frame.imagePath);
            require(file.open(QIODevice::ReadOnly),"region input");
            const auto bytes=file.readAll();
            const auto image=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8UC1,const_cast<char*>(bytes.constData())),cv::IMREAD_GRAYSCALE);
            require(!image.empty(),"region decode");
            const auto proposal=proposeLaserRegions(image);
            if(dualRecording){
                if(proposal.status!=RegionStatus::Found)
                    log<<name<<" frame "<<frame.number<<" region status "<<int(proposal.status)<<Qt::endl;
                require(proposal.status==RegionStatus::Found && proposal.boxes[0].endColumn<=proposal.boxes[1].firstColumn,
                        "two distinct automatic regions");
                require(proposal.joints[0].u<1300 && proposal.joints[1].u>1300,"physical left/right order");
                if(frame.number==images.front().number) {
                    initial=proposal;
                    if(name.contains("_171544_"))testMovingRegions(image,initial);
                }
                ++dualFrames;
            }else{
                require(proposal.status!=RegionStatus::Found,"false pair on single stripe");
                ++singleFrames;
            }
        }
        if(dualRecording){
            for (const auto &r:initial.boxes) log<<"ROI "<<r.firstColumn<<","<<r.firstRow<<" - "<<r.endColumn<<","<<r.endRow<<Qt::endl;
            const auto dual=analyzeTracks(images,initial.boxes[1],initial.boxes[0]);
            const auto reference=analyzeTracks(images,{720,1440,0,24,1300,2230},FitOptions{720,1440,0,24,540,1300});
            double maxDelta=0;
            for(int i=0;i<dual.size();++i)
                for(auto key:{"u","v","aux_u","aux_v"})
                    maxDelta=std::max(maxDelta,std::abs(dual[i].toObject()[key].toDouble()-reference[i].toObject()[key].toDouble()));
            log<<"vs manual max pixel delta "<<maxDelta<<Qt::endl;
            require(maxDelta<.001,"fixed automatic boxes vs reference boxes");
            double totalMs=0;
            for (const auto &r:dual) totalMs+=r.toObject()["fit_ms"].toDouble();
            log<<"mean dual ms="<<totalMs/dual.size()<<Qt::endl;
            int both=0;
            for(const auto &r:dual){
                const auto row=r.toObject();
                require(row["u"].isDouble()&&row["aux_u"].isDouble(),"dual detection");
                if (both || row["track_stable"].toBool())
                    require(row["locked_direction"].toInt()==-1 && row["aux_locked_direction"].toInt()==1,"independent direction lock");
                both+=row["track_stable"].toBool() && row["aux_stable"].toBool();
            }
            require(both==dual.size()-2,"dual stable count");
            log<<"Dual "<<dual.size()<<" stable="<<both<<Qt::endl;
        }
        const auto path = recordedAnalysisPath(folder);
        if (path.isEmpty())
            continue;
        ++cases;
        const auto original = loadRecordedAnalysis(path);
        const auto entry = replayStart(original);
        const int expected = name.contains("_181734_") ? 20 : name.contains("_181638_") ? 22 : 0;
        log << name << " candidate=" << (entry.candidate ? entry.candidate->sequence : 0)
            << " stable=" << entry.confirmationSequence << " time=" << entry.recordedConfirmationSeconds;
        require((entry.candidate ? entry.candidate->sequence : 0) == expected, "unexpected onset");
        if (expected)
            require(entry.mode==EntryMode::Appearance && entry.confirmationSequence == expected+2, "confirmation frame");
        if (QDir(folder).exists("frames.csv")) {
            const auto frames = loadRecordedFrames(folder);
            if (expected) {
                const auto start=replayFrames(frames,1,50,{200,1687,0,24,598,1984});
                require(start["entry_method"]=="从缝外进入" && start["candidate_frame"].toInt()==expected &&
                        start["confirmation_frame"].toInt()==expected+2,"start ROI vs hand-push recording");
                LaserTracker scan;
                AutoEntryDetector detector;
                const FitOptions startBox{660,1396,0,24,490,1433},trackBox{624,1360,0,24,1433,2377};
                if(name.contains("_181734_")){
                    const auto isolated=analyzeTracks(frames,startBox,trackBox);
                    int count=0;
                    for(int n=0;n<isolated.size();++n){
                        const auto row=isolated[n].toObject();
                        require((row["review"]=="end_review")== (n==104),"unexpected end review during solo tracking");
                        if(row["track_stable"].toBool()){
                            require(row["region_mode"]=="track_only" && n>=21 && n<100,"unexpected solo output");
                            ++count;
                        }
                    }
                    log<<" hand-push solo stable="<<count<<Qt::endl;
                    require(count==79,"hand-push tracking continuity");
                }
                for (int i=0;i<50;++i) {
                    QFile raw(frames[i].imagePath);
                    require(raw.open(QIODevice::ReadOnly),"raw hand scan");
                    auto bytes=raw.readAll();
                    const auto im=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8UC1,bytes.data()),cv::IMREAD_GRAYSCALE);
                    const auto elapsed=frames[i].elapsedSeconds;
                    const auto r=scan.push(im,startBox,trackBox,true,elapsed,true);
                    const auto &fit=r.primary.fit;
                    if(detector.push({i+1,elapsed,fit.point},std::string(fit.reason)=="no_supported_two_branch_joint"))break;
                }
                const auto result=detector.result();
                log<<" paired solo confirmation="<<result.confirmationSequence<<Qt::endl;
                require(result.candidate && result.candidate->sequence==expected &&
                        result.confirmationSequence==expected+2,"paired solo real scan");
            }
            const auto rows = refitRecording(folder, frames, 0);
            double ms=0;
            for(const auto &item:rows) ms+=item.toObject()["fit_ms"].toDouble();
            log << " avg_ms=" << ms/rows.size() << Qt::flush;
            require(rows.size() == original.size(), "frame count");
            weld::TrackGate gate;
            int stableCount=0;
            for (int i=0;i<rows.size();++i) {
                const auto a = rows[i].toObject(), b = original[i].toObject();
                std::optional<weld::PixelPoint> p;
                if(a["u"].isDouble()) p=weld::PixelPoint{a["u"].toDouble(),a["v"].toDouble()};
                stableCount+=gate.push(p,true,a["arrival_s"].toDouble());
                require(a["track_stable"].toBool()==(a["reason"]=="track_stable"),"gate label");
                if(name.contains("_181734_")) {
                    if(i==22) require(a["search"]=="local","local search");
                    if(i==100) require(a["search"]=="retry","full retry");
                    if(i==104) require(a["review"]=="end_review","end review frame");
                    if(i==101) require(a["search"]=="full","full on loss");
                }
                if (name.contains("_181734_") && i==102) {
                    const auto fit=fitRecordedFrame(frames[i],{200,1687,1,24,598,1984});
                    log<<" 103 support="<<fit.upperSupport<<"/"<<fit.lowerSupport<<" near="<<fit.nearSupport<<" angle="<<fit.angleDeg<<" "<<fit.reason<<Qt::endl;
                    require(!p && fit.rejected && fit.rejected->u==b["u"].toDouble() && fit.rejected->v==b["v"].toDouble(),"gap not rejected");
                    continue;
                }
                if (name.contains("_181210_")) {
                    require(p.has_value() && !b["u"].isDouble(),"wrong historical direction auto recovery");
                    if(i>=2) require(a["locked_direction"].toInt()==1,"right lock");
                    continue;
                }
                for (auto key : {"u","v","pair","device_id"})
                    require(a[key] == b[key], "pixel/ID regression");
            }
            require(replayStart(rows).confirmationSequence == entry.confirmationSequence, "raw vs CSV");
            if(name.contains("_181734_")) require(stableCount==79 && rows.last().toObject()["locked_direction"].toInt()==1,"hand right lock");
            log << " checked=" << rows.size()<<" stable="<<stableCount;
            if(name.contains("_181734_")) {
                TimingOptions opts;
                auto sim=simulateDelivery(rows,opts);
                require(sim.packets.size()==79 && sim.late==0 && sim.packets.front().frame==22 && sim.packets.back().frame==100,"on time simulation");
                opts.sendAckMs=200;
                auto delayed=simulateDelivery(rows,opts);
                require(delayed.late>0 && delayed.packets[1].ackMs>=delayed.packets[0].ackMs+200,"link backlog");
                QTemporaryDir scratch;
                const auto report=scratch.filePath("report.html");
                require(writeTrackReport(report,"<sample>",rows),"report");
                QFile file(report);
                require(file.open(QIODevice::ReadOnly),"open report");
                const auto html=QString::fromUtf8(file.readAll());
                require(html.contains("&lt;sample&gt;")&&html.contains("第 105 帧")&&html.contains("稳定跟踪 79 帧"),"report contents");
                require(saveSimulation(scratch.filePath("test.csv"),sim,TimingOptions{}),"save timing");
                if(argc>3){
                    const auto target=QDir(app.arguments().at(3));
                    require(target.exists() && writeTrackReport(target.filePath("手推150帧_跟踪报告.html"),"20261211_181734 · 离线回放 · 方向右 · 阈值 24",rows),"sample report");
                    require(saveSimulation(target.filePath("手推150帧_传送时序模拟.csv"),sim,TimingOptions{}),"sample timing");
                    log<<" packets="<<sim.packets.size()<<" min_slack="<<sim.minSlackMs<<" backlog_late="<<delayed.late;
                }
                // Replace two visible images with actual no-joint images, preserving timestamps.
                auto interrupted=std::vector<RecordedFrame>(frames.begin()+45,frames.begin()+57);
                interrupted[4].imagePath=frames.at(110).imagePath;
                interrupted[5].imagePath=frames.at(111).imagePath;
                const auto test=analyzeTracks(interrupted,{200,1687,1,24,598,1984});
                require(test[4].toObject()["review"]=="lost" && test[4].toObject()["search"]=="retry","occlusion");
                require(test[6].toObject()["reason"]=="track_pending" && test[7].toObject()["reason"]=="track_pending"
                       && test[8].toObject()["review"]=="reacquired" && test[9].toObject()["search"]=="local","recovery");
                for(const auto &item:test)require(item.toObject()["review"]!="end_review","short dropout");
                log<<" two-frame loss + recovery OK";
            }
            if (name.contains("_181210_")) {
                const auto fixed = refitRecording(folder, frames, 1);
                for (int i=0;i<fixed.size();++i)
                    for(auto key:{"u","v"}) require(fixed[i].toObject()[key]==rows[i].toObject()[key],"auto vs explicit");
                int valid = 0;
                for (const auto &r : fixed)
                    valid += r.toObject()["u"].isDouble();
                require(valid == 30 && !replayStart(fixed).candidate, "direction change");
                require(stableCount==28,"auto recovery stable count");
                log << " auto direction hits=" << valid;
            }
        }
        log << Qt::endl;
    }
    log<<"Auto pair "<<dualFrames<<" single rejected "<<singleFrames<<Qt::endl;
    require(dualFrames>=121 && singleFrames>=340,"missing region tests");
    require(cases >= 7, "missing recordings");
    const auto scans = loadRecordedFrames(app.arguments().at(2));
    const auto legacy = replayFrames(scans,26,50,{});
    log << "Legacy " << legacy["candidate_frame"].toInt() << "/" << legacy["confirmation_frame"].toInt() << Qt::endl;
    require(legacy["entry_method"]=="折点位置变化" && legacy["candidate_frame"].toInt()==38 &&
            legacy["confirmation_frame"].toInt()==40, "legacy regression");
    if (scans.front().number<=6 && scans.back().number>=65) {
        for(const auto &[first,last,expected] : std::vector<std::array<int,3>>{
                {6,30,0},{13,38,0},{16,40,38},{21,45,38},{26,50,38},{31,55,38},{33,58,38},{36,60,0},{41,65,0}}) {
            const auto result=replayFrames(scans,first,last,{});
            log<<"window "<<first<<"-"<<last<<" "<<result["status"].toString()<<Qt::endl;
            require(result["candidate_frame"].toInt()==expected &&
                    result["confirmation_frame"].toInt()==(expected?40:0),"window mismatch");
        }
    }
}
