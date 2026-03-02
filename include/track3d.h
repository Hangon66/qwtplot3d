#ifndef TRACK3D_H
#define TRACK3D_H

#include <QTimer>
#include <qwt3d_surfaceplot.h>
#include <qwt3d_function.h>
#include "pipe3dshapecalculator.h"
using namespace Qwt3D;

/**
 * @brief 3D轨迹显示类，继承自Qwt3D::SurfacePlot
 * 用于在3D空间中绘制和管理轨迹线、点等元素
 */
class track3D:public Qwt3D::SurfacePlot
{
public:
    track3D();
    
    /**
     * @brief 初始化Rosenbrock函数相关的设置
     */
    void rosenbrockinit();
    
    /**
     * @brief 通用数据加载函数
     */
    void init();

    /**
     * @brief 默认表格样式初始化函数
     */
    void DefaultInit();

    /**
     * @brief 初始化陀螺仪表格样式数据相关的设置
     * 
     */
    void initGyro();

    /**
     * @brief 更新贝塞尔曲线
     * @param sensorDataList 传感器数据列表
     * @param updateCoordinates 是否重新计算坐标系范围（默认true）
     */
    void updateBezierCurve(const QList<SensorData>& sensorDataList, bool updateCoordinates = true);

    
    /**
     * @brief 添加一条轨迹线
     * @param linename 轨迹线名称
     * @param linewidth 轨迹线宽度
     * @return 成功返回true，失败返回false
     */
    bool addLine(QString linename,int linewidth);
    
    /**
     * @brief 添加一个点
     * @param pointName 点的名称
     * @param color 点的颜色
     * @param lineWidth 线宽
     * @return 成功返回true，失败返回false
     */
    bool addPoint(QString pointName, int color,int lineWidth);
    
    /**
     * @brief 更新指定点的数据
     * @param pointName 点的名称
     * @param point 新的点坐标
     * @return 成功返回true，失败返回false
     */
    bool updatePointData(QString pointName,Qwt3D::Triple point);
    
    /**
     * @brief 删除指定名称的轨迹线
     * @param linename 要删除的轨迹线名称
     * @return 成功返回true，失败返回false
     */
    bool deleteLine(QString linename);
    
    /**
     * @brief 删除所有轨迹线
     * @return 成功返回true，失败返回false
     */
    bool deleteAllLine();
    
    /**
     * @brief 向指定轨迹线添加数据点
     * @param linename 轨迹线名称
     * @param point 要添加的点坐标
     * @return 成功返回true，失败返回false
     */
    bool addData(QString linename,Qwt3D::Triple point);
    
    /**
     * @brief 设置当前显示区域的最大最小值
     */
    void setCurMaxMin();
    
    /**
     * @brief 重新绘制
     */
    void replot();
    
    /**
     * @brief 将QColor转换为RGBA格式
     * @param qtColor Qt颜色对象
     * @return RGBA格式的颜色值
     */
    Qwt3D::RGBA colorToRGBA(const QColor& qtColor);

    // 3D绘图对象
    Qwt3D::SurfacePlot plot;
    
    // 存储轨迹线的映射表，键为轨迹名称，值为Line3D指针
    QMap<QString,Qwt3D::Line3D*> mLine;
    
    // 存储轨迹线大小的映射表，键为轨迹名称，值为轨迹点数量
    QMap<QString,int> mLineSize;
    
    // 测试数据容器，存储Line3D对象
    QVector<Line3D> testData;
    
    // 颜色索引，用于自动分配颜色
    int colorindex;
    
    // 基础颜色列表，用于为轨迹线分配不同颜色
    QVector<QColor> baseColors = {QColor(Qt::red), QColor(Qt::blue), QColor(Qt::black),QColor(Qt::green), /* 其他颜色 */};
    
    // 当前显示区域的坐标范围
    double myCurxMin;
    double myCurxMax;
    double myCuryMin;
    double myCuryMax;
    double myCurzMin;
    double myCurzMax;
    
    // 初始化时的XY轴范围（Z轴由函数决定）
    double myxMin=0;  // X轴最小值
    double myxMax=10;  // X轴最大值
    double myyMin=0;   // Y轴最小值
    double myyMax=10;     // Y轴最大值
    
    // 限制绘制区域Z轴的最大范围
    double myzMin=0;      // Z轴最小值
    double myzMax=10;   // Z轴最大值

    // 数据点上限
    int m_limit=50;
    
    // 新点标志
    bool newpoint;
    
    // 默认线宽
    int defaultWidth=2;

    Pipe3DShapeCalculator *m_shapeCalculator; // 管道3D形状计算类

};

#endif // TRACK3D_H