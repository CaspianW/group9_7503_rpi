"""Offline inspection artifacts; no server, remote scripts, or network requests."""
import base64
import html
import io
import math
from PIL import Image,ImageDraw,ImageFont

from .geometry import Pose
from .feedback import LIFT_UP,LIFT_DOWN

COLORS={'A':'#1f70ad','B':'#13816c','C':'#8353bb','D':'#cf742c','END':'#506078'}


def render(world,legs,folder,result=None):
    width,height=1460,920
    scale=360.;x0,y0=60.,840.
    def xy(p):
        if isinstance(p,Pose):return x0+p.x*scale,y0-p.y*scale
        return x0+p[0]*scale,y0-p[1]*scale
    raster=Image.open(world.folder/'field.pgm').convert('RGB')
    image=Image.new('RGB',(width,height),'#f3f6fa');draw=ImageDraw.Draw(image)
    normal='C:/Windows/Fonts/msyh.ttc';bold='C:/Windows/Fonts/msyhbd.ttc'
    import os
    normal=normal if os.path.exists(normal) else 'DejaVuSans.ttf'
    bold=bold if os.path.exists(bold) else 'DejaVuSans.ttf'
    def font(size,weight=False):return ImageFont.truetype(bold if weight else normal,size)
    png=io.BytesIO();raster.save(png,format='PNG')
    mx=x0+world.origin[0]*scale;my=y0-(world.origin[1]+world.height*world.resolution)*scale
    mw=world.width*world.resolution*scale;mh=world.height*world.resolution*scale
    image.paste(raster.resize((round(mw),round(mh))),(round(mx),round(my)))
    svg=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
         f'<rect width="{width}" height="{height}" fill="#f3f6fa"/>',
         f'<image x="{mx}" y="{my}" width="{mw}" height="{mh}" href="data:image/png;base64,{base64.b64encode(png.getvalue()).decode()}"/>']
    def label(x,y,value,size=20,color='#26374a',weight=False):
        draw.text((x,y),value,font=font(size,weight),fill=color)
        svg.append(f'<text x="{x}" y="{y+size}" fill="{color}" font-family="Microsoft YaHei, sans-serif" font-size="{size}" font-weight="{700 if weight else 400}">{html.escape(value)}</text>')
    label(50,20,'AutoMap V2 现有地图上的新规划路线',34,weight=True)
    label(50,69,'坐标保持BlueRoute原地图；彩色路径重新计算，未使用旧路线折线。',20)
    for leg in legs:
        color=COLORS[leg['id'].split('.')[0]]
        points=[xy(p) for p in leg['poses']]
        if len(points)>1:
            draw.line(points,fill=color,width=4 if leg['loaded'] else 2)
            svg.append(f'<polyline points="'+ ' '.join(f'{x:.2f},{y:.2f}' for x,y in points)+f'" fill="none" stroke="{color}" stroke-width="{4 if leg["loaded"] else 2}" opacity=".8"/>')
    def rack(pose,title,color):
        hx,hy=world.rack_half;c,s=math.cos(pose.yaw),math.sin(pose.yaw)
        points=[xy((pose.x+c*x-s*y,pose.y+s*x+c*y)) for x,y in ((-hx,-hy),(hx,-hy),(hx,hy),(-hx,hy))]
        draw.polygon(points,outline=color,width=3)
        svg.append('<polygon points="'+' '.join(f'{x:.2f},{y:.2f}' for x,y in points)+f'" fill="none" stroke="{color}" stroke-width="3"/>')
        x,y=xy(pose);label(x-20,y-12,title,20,color,True)
    for name,pose in world.initial.items():rack(pose,name+'取',COLORS[name])
    for name,station in world.stations.items():rack(station['landed_rack'],name+'放',COLORS[name])
    for name,values in [('START',world.model['start_nominal']),('END',world.model['end_measured'])]:
        x,y=xy(values);draw.ellipse((x-7,y-7,x+7,y+7),fill='#1b2d45')
        svg.append(f'<circle cx="{x}" cy="{y}" r="7" fill="#1b2d45"/>');label(x+9,y-12,name,19,weight=True)
    label(1185,150,'路线检查',25,weight=True)
    label(1185,205,f'{len(legs)} 段已规划',21)
    label(1185,246,f'{sum(sum(Pose.of(a).distance(Pose.of(b)) for a,b in zip(v["poses"],v["poses"][1:])) for v in legs):.2f} m 平移',21)
    label(1185,295,'车体 + 货架外廓',18)
    label(1185,329,'净空保留 25 mm',18)
    for i,(name,color) in enumerate(COLORS.items()):label(1190,390+i*41,name,22,color,True)
    label(50,873,'仅本地静态规划与运动学模拟；未上传树莓派，未作为真实扫码或实车验收证据。',20,color='#9b432e')
    svg.append('</svg>');diagram='\n'.join(svg)
    (folder/'route.svg').write_text(diagram,encoding='utf-8');image.save(folder/'route.png')
    summary='静态地图检查通过' if result is None else ('运动学模拟通过' if result['success'] else '运动学模拟失败：'+str(result['reason']))
    details='' if result is None else f'<p>模式：{html.escape(result["mode"])}；证据：{html.escape(result["evidence"])}。送达：{", ".join(result["delivered"])}；模拟START至END：{result["elapsed_s"] or 0:.2f}秒。该用时不预测实车成绩。</p>'
    document=f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>AutoMap V2 本地验证</title><style>body{{font:17px/1.8 "Microsoft YaHei",sans-serif;margin:30px auto;max-width:1450px;padding:20px;color:#26374a;background:#f3f6fa}}svg{{width:100%;height:auto}}pre{{background:#e5edf5;padding:20px;white-space:pre-wrap}}h1{{font-size:30px}}</style><h1>AutoMap V2 本地验证报告</h1><p>{html.escape(summary)}</p>{details}{diagram}<p>程序从实机地图和点位重新生成路径。图示保留初始取货架与最终放置架；规划每段时分别更新占用状态，并非将全部货架同时视为存在。</p><pre>场外准备 → 等待入场 → 雷达定位 → 限加速度自动对位 → 真实START扫码 → 回正
A/B/C/D：扫码 → 激光闭环入架 → {LIFT_UP}°抬升 → 载货规划 → 校验放置和退出 → {LIFT_DOWN}°下降 → 后退退出
四架送达 → 真实END扫码 → 停车保存报告
故障 → 零速停车 → 保留载荷状态 → 记录具体反馈及失败原因</pre><p>完整状态与路径见同目录JSON。ROS硬件适配器尚未在树莓派执行。不得将模拟二维码和模拟升降回执当作物理传感器证据。</p></html>'''
    (folder/'report.html').write_text(document,encoding='utf-8')
