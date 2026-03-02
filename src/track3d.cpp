#include "track3d.h"
#include <QDebug>
#include "qwt3d_enrichment_std.h"


class Rosenbrock : public Function
{
public:

  Rosenbrock(SurfacePlot& pw)
  :Function(pw)
  {

  }

  double operator()(double x, double y)
  {
    return 2*x*y;//z轴初始范围与该函数相关
  }
};


track3D::track3D()
{
    initGyro();
}

void track3D::rosenbrockinit()
{
    qDebug() << QString::fromUtf8("rosenbrockinit() - 开始初始化坐标系");
    qDebug() << QString::fromUtf8("传入参数: X[%1, %2], Y[%3, %4], Z[%5, %6]")
                .arg(myxMin).arg(myxMax).arg(myyMin).arg(myyMax).arg(myzMin).arg(myzMax);
    
    //更新坐标轴样式
    Rosenbrock rosenbrock(*this);
    rosenbrock.setMesh(10,10);  // 设置网格分辨率
    rosenbrock.setDomain(myxMin,myxMax,myyMin,myyMax);
    rosenbrock.setMinZ(myzMin);
    rosenbrock.setMaxZ(myzMax);
    rosenbrock.create();
    
    // 强制刷新显示，确保坐标系更新
    updateGL();
    
    qDebug() << QString::fromUtf8("rosenbrockinit() - 初始化完成，已调用 updateGL()");
}
//
void track3D::init()
{
    //初始化
    addLine("firstLine",defaultWidth);
    replot();
}

void track3D::DefaultInit()
{
    // 设置图表的标题
    setTitle("GPS");

    // 设置绘图样式为线条三维样式
    setPlotStyle(Qwt3D::LINE3D_STYLE);

    // 创建一个Rosenbrock函数对象，并将其与当前SurfacePlot对象关联
    Rosenbrock rosenbrock(*this);
    // 设置网格的分辨率为10x10
    rosenbrock.setMesh(10,10);
    // 设置函数的定义域为x,y都在0到100之间
    rosenbrock.setDomain(myxMin,myxMax,myyMin,myyMax);
    rosenbrock.setMinZ(myzMin);
    rosenbrock.setMaxZ(myzMax);
    //创建三维表面
    rosenbrock.create();

    // 设置坐标轴的网格线显示，仅在左侧、背面和底面显示
//    coordinates()->setGridLines(true,false,Qwt3D::LEFT|Qwt3D::BACK|Qwt3D::FLOOR);
    // 为每个坐标轴设置主刻度和次刻度数量
    for (unsigned i=0; i!=coordinates()->axes.size(); ++i)
    {
        coordinates()->axes[i].setMajors(7); // 主刻度数量
        coordinates()->axes[i].setMinors(4); // 次刻度数量
    }

    // 设置各坐标轴的标签
    coordinates()->axes[X1].setLabelString("经度/°");
    coordinates()->axes[Y1].setLabelString("纬度/°");
    coordinates()->axes[Z1].setLabelString("高度/km"); // 注意：这里的Omega注释可能是指z轴的标签在Unicode中有特殊字符，但此处直接使用"z-axis"

    // 设置坐标轴样式为盒子样式
    setCoordinateStyle(BOX);
    //
//    setCoordinateStyle(FRAME);
    setZoom(0.9);   //设置缩放
    setRotation(20, 0, -10.0); // 设置初始旋转角度
    init();
}

void track3D::initGyro()
{
    setTitle("data");
    setPlotStyle(Qwt3D::LINE3D_STYLE);
    
    // 先不初始化 Rosenbrock，等计算完数据范围再初始化
    
    coordinates()->setGridLines(true,false,Qwt3D::LEFT|Qwt3D::BACK|Qwt3D::FLOOR);
    for (unsigned i=0; i!=coordinates()->axes.size(); ++i)
    {
    coordinates()->axes[i].setMajors(7);
    coordinates()->axes[i].setMinors(4);
    }

    setCoordinateStyle(FRAME);

    // 准备示例输入数据
    QList<SensorData> sensorDataList = {
        SensorData(0.0, -46.8, -72.9),
        SensorData(1.27, -29.46, -71.54),
        SensorData(1.84, -2.8, -73.01),
        SensorData(1.79, 10.8, -71.42),
        SensorData(1.085, 32.4, -73.03)
    };

    m_shapeCalculator = new Pipe3DShapeCalculator(2.0);
    // 计算传感器坐标 (即贝塞尔曲线控制点)
    QList<QVector3D> controlPoints = m_shapeCalculator->calculateSensorPoints(sensorDataList);

    qDebug() << "Calculated Sensor Points (Control Points):";
    for (int i = 0; i < controlPoints.size(); ++i) {
        const QVector3D& pt = controlPoints[i];
        qDebug() << QString("S%1: (%2, %3, %4)").arg(i).arg(pt.x()).arg(pt.y()).arg(pt.z());
    }

    // 计算贝塞尔曲线上的点 (按顺序排列，用于绘制)
    int precision = 50; // 设置绘制精度
    QList<QVector3D> bezierCurvePoints = m_shapeCalculator->calculateBezierCurve(controlPoints, precision);
    
    // 根据你的调试偏好，打印数据范围
    double minX = 1e10, maxX = -1e10, minY = 1e10, maxY = -1e10, minZ = 1e10, maxZ = -1e10;
    for(const auto& pt : bezierCurvePoints) {
        if(pt.x() < minX) minX = pt.x();
        if(pt.x() > maxX) maxX = pt.x();
        if(pt.y() < minY) minY = pt.y();
        if(pt.y() > maxY) maxY = pt.y();
        if(pt.z() < minZ) minZ = pt.z();
        if(pt.z() > maxZ) maxZ = pt.z();
    }
    qDebug() << QString::fromUtf8("数据范围: X[%1, %2], Y[%3, %4], Z[%5, %6]")
                .arg(minX,0,'f',2).arg(maxX,0,'f',2)
                .arg(minY,0,'f',2).arg(maxY,0,'f',2)
                .arg(minZ,0,'f',2).arg(maxZ,0,'f',2);
    
    // 根据数据动态调整坐标系范围（留出 30% 的边距）
    double xRange = maxX - minX;
    double yRange = maxY - minY;
    double zRange = maxZ - minZ;
    
    // 计算数据中心点
    double xCenter = (maxX + minX) / 2.0;
    double yCenter = (maxY + minY) / 2.0;
    double zCenter = (maxZ + minZ) / 2.0;
    
    // 找到最大范围，作为所有轴的统一范围基准
    double maxDataRange = qMax(qMax(xRange, yRange), zRange);
    
    // 留出 30% 边距后的统一范围
    double unifiedRange = maxDataRange * 1.3;  // 数据范围 + 30% 边距
    double halfRange = unifiedRange / 2.0;
    
    // 以数据中心为基准，设置统一的坐标范围（形成正方体）
    myxMin = xCenter - halfRange;
    myxMax = xCenter + halfRange;
    myyMin = yCenter - halfRange;
    myyMax = yCenter + halfRange;
    myzMin = zCenter - halfRange;
    myzMax = zCenter + halfRange;
    
    qDebug() << QString::fromUtf8("数据中心点: X=%.2f, Y=%.2f, Z=%.2f").arg(xCenter).arg(yCenter).arg(zCenter);
    qDebug() << QString::fromUtf8("最大数据范围: %.2f, 统一范围: %.2f").arg(maxDataRange).arg(unifiedRange);
    
    qDebug() << QString::fromUtf8("调整后坐标系: X[%1, %2], Y[%3, %4], Z[%5, %6]")
                .arg(myxMin,0,'f',2).arg(myxMax,0,'f',2)
                .arg(myyMin,0,'f',2).arg(myyMax,0,'f',2)
                .arg(myzMin,0,'f',2).arg(myzMax,0,'f',2);
    // 重新初始化坐标系
    rosenbrockinit();
    
    // 在 rosenbrockinit() 之后设置坐标轴标签，确保不被清空
    // 为所有 X 轴边设置标签
    coordinates()->axes[X1].setLabelString("x-axis");
    coordinates()->axes[X2].setLabelString("x-axis");
    coordinates()->axes[X3].setLabelString("x-axis");
    coordinates()->axes[X4].setLabelString("x-axis");
    
    // 为所有 Y 轴边设置标签
    coordinates()->axes[Y1].setLabelString("y-axis");
    coordinates()->axes[Y2].setLabelString("y-axis");
    coordinates()->axes[Y3].setLabelString("y-axis");
    coordinates()->axes[Y4].setLabelString("y-axis");
    
    // 为所有 Z 轴边设置标签
    coordinates()->axes[Z1].setLabelString(QString::fromUtf8("深度"));
    coordinates()->axes[Z2].setLabelString(QString::fromUtf8("深度"));
    coordinates()->axes[Z3].setLabelString(QString::fromUtf8("深度"));
    coordinates()->axes[Z4].setLabelString(QString::fromUtf8("深度"));
    
    std::vector<Line3D> data;
    
    // 1. 绘制贝塞尔曲线（红色）
    Qwt3D::Line3D _l3d;
    Qwt3D::Line3D *myLine1 = dynamic_cast<Qwt3D::Line3D *>(addEnrichment(_l3d));
    myLine1->configure(2, true);  // 线宽2
    myLine1->setLineColor(Qwt3D::RGBA(1, 0, 0, 1));  // 红色
    
    qDebug() << QString::fromUtf8("开始添加贝塞尔曲线点");
    for(int i = 0; i < bezierCurvePoints.size(); i++) {
        double x = bezierCurvePoints[i].x();
        double y = bezierCurvePoints[i].y();
        double z = bezierCurvePoints[i].z();
        myLine1->add(Qwt3D::Triple(x, y, z));
    }
    qDebug() << QString::fromUtf8("贝塞尔曲线点添加完成，共%1个").arg(bezierCurvePoints.size());
    
    data.push_back(*myLine1);
    myLine1->clear();
    qDebug() << QString::fromUtf8("贝塞尔曲线已添加到data容器，当前data.size=%1").arg(data.size());
    
    // 2. 绘制控制点（蓝色虚线，所有控制点集合在一个Line3D对象中）
    qDebug() << QString::fromUtf8("开始绘制控制点，共%1个").arg(controlPoints.size());
    
    // 创建一个Line3D对象用于绘制所有控制点
    Qwt3D::Line3D _controlPoints;
    Qwt3D::Line3D *controlPointsLine = dynamic_cast<Qwt3D::Line3D *>(addEnrichment(_controlPoints));
    controlPointsLine->configure(2, true);  // 设置线宽与贝塞尔曲线一致
    controlPointsLine->setLineColor(Qwt3D::RGBA(0, 0, 1, 1));  // 蓝色
    controlPointsLine->setStipple(true, 2, 0x00FF);  // 启用虚线：factor=2, pattern=0x00FF（短虚线）
    
    // 添加所有控制点到同一个Line3D对象
    for(int i = 0; i < controlPoints.size(); i++) {
        double x = controlPoints[i].x();
        double y = controlPoints[i].y();
        double z = controlPoints[i].z();
        
        controlPointsLine->add(Qwt3D::Triple(x, y, z));
        qDebug() << QString::fromUtf8("准备绘制控制点%1: (%2, %3, %4)")
                    .arg(i).arg(x, 0, 'f', 2).arg(y, 0, 'f', 2).arg(z, 0, 'f', 2);
    }
    
    // 将控制点Line3D对象添加到data容器
    data.push_back(*controlPointsLine);
    controlPointsLine->clear();
    
    qDebug() << QString::fromUtf8("所有控制点绘制完成（蓝色虚线），data容器最终大小=%1").arg(data.size());

    setRotation(20, 0, -80.0); // 设置初始旋转角度
    updateData(data);
    updateGL();
}

void track3D::updateBezierCurve(const QList<SensorData>& sensorDataList, bool updateCoordinates)
{
    qDebug() << QString::fromUtf8("开始更新贝塞尔曲线, 传感器数据点数: %1").arg(sensorDataList.size());
    
    // 计算传感器坐标 (即贝塞尔曲线控制点)
    QList<QVector3D> controlPoints = m_shapeCalculator->calculateSensorPoints(sensorDataList);
    
    // 计算贝塞尔曲线上的点
    int precision = 50;
    QList<QVector3D> bezierCurvePoints = m_shapeCalculator->calculateBezierCurve(controlPoints, precision);
    qDebug() << QString::fromUtf8("更新后贝塞尔曲线点数: %1").arg(bezierCurvePoints.size());
    
    // 如果需要更新坐标系范围
    if (updateCoordinates) {
        // 计算数据范围
        double minX = 1e10, maxX = -1e10, minY = 1e10, maxY = -1e10, minZ = 1e10, maxZ = -1e10;
        for(const auto& pt : bezierCurvePoints) {
            if(pt.x() < minX) minX = pt.x();
            if(pt.x() > maxX) maxX = pt.x();
            if(pt.y() < minY) minY = pt.y();
            if(pt.y() > maxY) maxY = pt.y();
            if(pt.z() < minZ) minZ = pt.z();
            if(pt.z() > maxZ) maxZ = pt.z();
        }
        
        qDebug() << QString::fromUtf8("数据范围: X[%1, %2], Y[%3, %4], Z[%5, %6]")
                    .arg(minX,0,'f',2).arg(maxX,0,'f',2)
                    .arg(minY,0,'f',2).arg(maxY,0,'f',2)
                    .arg(minZ,0,'f',2).arg(maxZ,0,'f',2);
        
        // 根据数据动态调整坐标系范围
        double xRange = maxX - minX;
        double yRange = maxY - minY;
        double zRange = maxZ - minZ;
        
        double xCenter = (maxX + minX) / 2.0;
        double yCenter = (maxY + minY) / 2.0;
        double zCenter = (maxZ + minZ) / 2.0;
        
        double maxDataRange = qMax(qMax(xRange, yRange), zRange);
        double unifiedRange = maxDataRange * 1.3;
        double halfRange = unifiedRange / 2.0;
        
        myxMin = xCenter - halfRange;
        myxMax = xCenter + halfRange;
        myyMin = yCenter - halfRange;
        myyMax = yCenter + halfRange;
        myzMin = zCenter - halfRange;
        myzMax = zCenter + halfRange;
        
        qDebug() << QString::fromUtf8("调整后坐标系: X[%1, %2], Y[%3, %4], Z[%5, %6]")
                    .arg(myxMin,0,'f',2).arg(myxMax,0,'f',2)
                    .arg(myyMin,0,'f',2).arg(myyMax,0,'f',2)
                    .arg(myzMin,0,'f',2).arg(myzMax,0,'f',2);
        
        // 重新初始化坐标系
        rosenbrockinit();
        
        // 重新设置坐标轴标签
        coordinates()->axes[X1].setLabelString("x-axis");
        coordinates()->axes[X2].setLabelString("x-axis");
        coordinates()->axes[X3].setLabelString("x-axis");
        coordinates()->axes[X4].setLabelString("x-axis");
        coordinates()->axes[Y1].setLabelString("y-axis");
        coordinates()->axes[Y2].setLabelString("y-axis");
        coordinates()->axes[Y3].setLabelString("y-axis");
        coordinates()->axes[Y4].setLabelString("y-axis");
        coordinates()->axes[Z1].setLabelString(QString::fromUtf8("深度"));
        coordinates()->axes[Z2].setLabelString(QString::fromUtf8("深度"));
        coordinates()->axes[Z3].setLabelString(QString::fromUtf8("深度"));
        coordinates()->axes[Z4].setLabelString(QString::fromUtf8("深度"));
    }
    
    // 创建新的Line3D对象
    std::vector<Line3D> data;
    
    // 1. 绘制贝塞尔曲线（红色）
    Qwt3D::Line3D _l3d;
    Qwt3D::Line3D *myLine1 = dynamic_cast<Qwt3D::Line3D *>(addEnrichment(_l3d));
    myLine1->configure(2, true);
    myLine1->setLineColor(Qwt3D::RGBA(1, 0, 0, 1));  // 红色
    
    // 添加曲线点
    qDebug() << QString::fromUtf8("开始添加贝塞尔曲线点");
    for(int i = 0; i < bezierCurvePoints.size(); i++) {
        double x = bezierCurvePoints[i].x();
        double y = bezierCurvePoints[i].y();
        double z = bezierCurvePoints[i].z();
        myLine1->add(Qwt3D::Triple(x, y, z));
    }
    qDebug() << QString::fromUtf8("贝塞尔曲线点添加完成，共%1个").arg(bezierCurvePoints.size());
    
    // 值拷贝到data容器
    data.push_back(*myLine1);
    myLine1->clear();
    qDebug() << QString::fromUtf8("更新：贝塞尔曲线已添加到data容器，当前data.size=%1").arg(data.size());
    
    // 2. 绘制控制点（蓝色虚线，所有控制点集合在一个Line3D对象中）
    qDebug() << QString::fromUtf8("更新：开始绘制控制点，共%1个").arg(controlPoints.size());
    
    // 创建一个Line3D对象用于绘制所有控制点
    Qwt3D::Line3D _controlPoints;
    Qwt3D::Line3D *controlPointsLine = dynamic_cast<Qwt3D::Line3D *>(addEnrichment(_controlPoints));
    controlPointsLine->configure(2, true);  // 设置线宽与贝塞尔曲线一致
    controlPointsLine->setLineColor(Qwt3D::RGBA(0, 0, 1, 1));  // 蓝色
    controlPointsLine->setStipple(true, 2, 0x00FF);  // 启用虚线
    
    // 添加所有控制点到同一个Line3D对象
    for(int i = 0; i < controlPoints.size(); i++) {
        double x = controlPoints[i].x();
        double y = controlPoints[i].y();
        double z = controlPoints[i].z();
        
        controlPointsLine->add(Qwt3D::Triple(x, y, z));
        qDebug() << QString::fromUtf8("更新：准备绘制控制点%1: (%2, %3, %4)")
                    .arg(i).arg(x, 0, 'f', 2).arg(y, 0, 'f', 2).arg(z, 0, 'f', 2);
    }
    
    // 将控制点Line3D对象添加到data容器
    data.push_back(*controlPointsLine);
    controlPointsLine->clear();
    
    qDebug() << QString::fromUtf8("更新：所有控制点绘制完成（蓝色虚线），data容器最终大小=%1").arg(data.size());
    
    // 更新显示
    updateData(data);
    updateGL();
    
    qDebug() << QString::fromUtf8("贝塞尔曲线更新完成");
}


//添加轨迹线
bool track3D::addLine(QString linename,int linewidth)
{
    //如果没有，则进行添加
        if(!mLine.contains(linename))
        {
            Qwt3D::Line3D _l3d;
            Qwt3D::Line3D *myLine1 = dynamic_cast<Qwt3D::Line3D *>(this->addEnrichment(_l3d));
            myLine1->configure(linewidth,true);
            colorindex = colorindex % 2;
            myLine1->setLineColor(colorToRGBA(baseColors[colorindex]));  //设置默认颜色为红色
            colorindex++;
            mLine.insert(linename,myLine1);
            return true;
        }
        return false;
}

bool track3D::addPoint(QString pointName,int color, int lineWidth)
{
    //实现方法：按照正常线段添加曲线  更新时只保留一个点位
    //如果没有，则进行添加
        if(!mLine.contains(pointName))
        {
            Qwt3D::Line3D _l3d;
            Qwt3D::Line3D *myLine1 = dynamic_cast<Qwt3D::Line3D *>(this->addEnrichment(_l3d));
            myLine1->configure(lineWidth,true);
            myLine1->setLineColor(colorToRGBA(baseColors[color]));
            mLine.insert(pointName,myLine1);
            return true;
        }
        return false;
}
//更新标识线-动态绘制时每次调用该函数使得线段长度固定
bool track3D::updatePointData(QString pointName, Triple point)
{
    //更新点的坐标
    if(mLine.contains(pointName)){
        mLineSize[pointName]+=1;
        auto it = mLine.find(pointName);
        if(mLineSize[pointName] > m_limit){
            //删除原来的数据
            it.value()->clear();
            mLineSize[pointName] = 0;
        }
        //更新点
        it.value()->add(point);
        return true;
    }
    return false;
}
//删除单挑轨迹线
bool track3D::deleteLine(QString linename)
{
    if(mLine.contains(linename))   //如果包含
        {
            auto it = mLine.find(linename);
            it.value()->clear();
            this->degrade(it.value());
            mLine.remove(linename);
            return true;
        }
        return false;
}
//删除所有轨迹线
bool track3D::deleteAllLine()
{
    for(auto line:mLine)
        {
            line->clear();   //移除所有曲线数据
            this->degrade(line);
        }
        mLine.clear();  //移除所有曲线
        return true;
}

bool track3D::addData(QString linename, Triple point)
{
    if(mLine.contains(linename))   //如果包含
        {
            //设置最大和最小
            bool nochange = false;
            if (point.x < myCurxMin)
                myCurxMin = point.x;
            else if (point.x > myCurxMax)
                myCurxMax = point.x;
            else if (point.y < myCuryMin)
                myCuryMin = point.y;
            else if (point.y > myCuryMax)
                myCuryMax = point.y;
            else if (point.z < myCurzMin)
                myCurzMin = point.z;
            else if (point.z > myCurzMax)
                myCurzMax = point.z;
            else
                nochange = true;
            if(!nochange)
                setCurMaxMin();
            auto it = mLine.find(linename);
            it.value()->add(point);
//            testData.append(*it.value());
//            //上限处理
//            if(testData.size()>m_limit)
//            {
//                testData.remove(0);
//            }
            newpoint = true;
            return true;
        }
        else
        {
            //没有这条线  创造新的
            if(addLine(linename,defaultWidth))
                return true;
            return false;
    }
}

void track3D::setCurMaxMin()
{
    //动态调整空间范围
    if (myCurxMin < myxMin) myxMin = myCurxMin;
    if (myCurxMax > myxMax) myxMax = myCurxMax;
    if (myCuryMin < myyMin) myyMin = myCuryMin;
    if (myCuryMax > myyMax) myyMax = myCuryMax;
   if (myCurzMin < myzMin) myzMin = myCurzMin;
   if (myCurzMax > myzMax) myzMax = myCurzMax;
    rosenbrockinit();
}

void track3D::replot()
{
    std::vector<Line3D> lineContain;
    for(auto line:mLine)
        {
            lineContain.push_back(*line);
            //方法1  单独为线段更新
//            updateData(*line);
//            updateGL();
        }
    //存在两条以上曲线时，必须使用此方法更新数据（参数为vector<Line3D>）
    updateData(lineContain);
    updateGL();

}


//qColor  2 RGBA
RGBA track3D::colorToRGBA(const QColor &qtColor)
{
    Qwt3D::RGBA qwt3DColor;
    qwt3DColor.r = qtColor.redF();  // 获取红色分量并转换为0.0到1.0的范围
    qwt3DColor.g = qtColor.greenF(); // 获取绿色分量并转换为0.0到1.0的范围
    qwt3DColor.b = qtColor.blueF();  // 获取蓝色分量并转换为0.0到1.0的范围
    qwt3DColor.a = qtColor.alphaF(); // 获取透明度分量并转换为0.0到1.0的范围
    return qwt3DColor;
}
