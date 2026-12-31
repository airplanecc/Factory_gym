"""Photo-guided equipment. Local -X faces the inspection camera."""
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from urdf_assets import Urdf, BLUE, STEEL, DARK_STEEL, GREEN, RED, IVORY, CONCRETE

PHOTO = Path(__file__).parent / "南化实景细节"
BLACK = (.09, .10, .105)
TEAL = (.12, .53, .58)
GOLD = (.87, .57, .10)
RISE = .28

# Y, height, face texture. Controls continue to accept 0–100 percent of span.
GAUGES = {
    4: [(.24, 2.28, "mpa4")],
    6: [(.64, 1.64, "supply"), (.37, 1.64, "output"), (.10, 1.64, "diff"),
        (-1.03, 1.29, "mpa4")],
    14: [(-.13, 1.86, "process"), (-.39, 1.86, "process"),
         (-.13, 1.57, "process"), (-.13, 1.28, "process")],
}


def make_faces(directory):
    for name, maximum, unit, green in [
        ("mpa4", 4, "MPa", (.16,.51)), ("supply", 1.6, "MPa", (.28,.5)),
        ("output", .16, "MPa", (.65,.83)), ("diff", 2, "kPa", (.1,.5)),
        ("process", .4, "MPa", (.12,.36))]:
        im = Image.new("RGB", (512,512), "#f5f4e9")
        draw = ImageDraw.Draw(im)
        def point(r, a):
            angle = math.radians(250*a-125)
            return 256+r*math.sin(angle), 256-r*math.cos(angle)
        for i in range(200):
            color = "#07997b" if green[0] <= i/200 <= green[1] else "#c42137"
            draw.line([point(212,i/200),point(212,(i+1)/200)],color,18)
        for i in range(41):
            draw.line([point(244,i/40), point(204 if i%10==0 else 223,i/40)],"#20272e",4)
            if i%10==0:
                draw.text(point(164,i/40),f"{maximum*i/40:g}",font=ImageFont.truetype(
                    "DejaVuSans.ttf",35),fill="#19222b",anchor="mm")
        draw.text((256,340),unit,font=ImageFont.truetype("DejaVuSans-Bold.ttf",31),
                  fill="#242531",anchor="mm")
        im.save(directory / (name+".png"))


def plate(model, task, directory, name, image, center, width, height):
    """UV plane for stationary markings, bound to a fixed link in Gym."""
    image.save(directory / (name+".png"))
    rows = []
    for u,v in [(0,0),(1,0),(1,1),(0,1)]:
        rows += [f"v 0 {(.5-u)*width} {(v-.5)*height}", f"vt {u} {v}"]
    rows += ["f 1/1 2/2 3/3","f 1/1 3/3 4/4"]
    (directory / (name+".obj")).write_text("\n".join(rows)+"\n")
    link = model.link(name)
    model.joint(name+"_fixed",link,center)
    model.part(name,("mesh",{"filename":name+".obj"}),(0,0,0),(1,1,1),False,link=link)
    task.setdefault("surface_textures",{})[name] = name+".png"


def panel(model, task, directory):
    box, tube = model.box, model.tube
    cabinet = task["device"] == 6
    if cabinet:
        source = Image.open(PHOTO/"4号巡检点仪表细节2.jpg")
        holes = [(270,402,68),(432,399,66),(598,394,78)]
        quad = (187,215,186,1705,1175,1705,1140,180)
        width, height, y, z = 1.59, 1.84, -.02, .98
    else:
        source = Image.open(PHOTO/"10号巡检点仪表细节.jpg")
        holes = [(766,564,70),(910,566,70),(758,721,69),(752,885,70),(378,809,29)]
        quad = (116,378,89,1008,1243,1027,1264,409)
        width, height, y, z = 2.08, 1.13, 0, 1.60
    draw = ImageDraw.Draw(source)
    for u,v,r in holes:
        draw.ellipse((u-r,v-r,u+r,v+r),fill=(162,156,144))
    face = source.transform((1024,1024),Image.Transform.QUAD,quad,Image.Resampling.BILINEAR)
    box("back",(.23,width,height),(.19,y,z),STEEL)
    plate(model,task,directory,"fascia_"+str(task["device"]),face,(.071,y,z),width,height)
    for side in [-1,1]:
        box(f"leg{side}",(.14,.08,z),(.19,side*(width/2-.05),z/2),DARK_STEEL)
    if cabinet:
        box("aux",(.28,.62,.98),(.24,-1.19,.63),IVORY)
        aux = Image.open(PHOTO/"4号巡检点仪表细节3.jpg").crop((250,222,1004,1433))
        plate(model,task,directory,"switches",aux,(.096,-1.19,.63),.62,.98)
        tube("line",.09,2.15,(.44,-1.05,1.075),STEEL)
        tube("tap",.023,.36,(0,-1.03,1.11),STEEL)
        for i in range(5):
            tube(f"lead{i}",.016,.18,(.21,-1.39+i*.1,.09),BLACK)
        for i in range(3):
            tube(f"selector{i}",.053,.052,(.05,.24-i*.25,.44),RED,"x")
        return
    box("skid",(.83,2.34,.12),(.16,0,.06),DARK_STEEL)
    box("rail",(.11,2.08,.065),(.15,0,.61),STEEL)
    for i in range(4):
        y = .75-.50*i
        tube(f"motor{i}",.18,.48,(.16,y,.32),BLACK,"x")
        tube(f"hub{i}",.075,.11,(-.10,y,.32),DARK_STEEL,"x")
        box(f"foot{i}",(.43,.32,.11),(.18,y,.165),BLACK)
        for j,h in enumerate((.77,2.27)):
            tube(f"sender{i}_{j}",.074,.14,(.10,y,h),DARK_STEEL,"x")
            tube(f"lens{i}_{j}",.052,.018,(.024,y,h),BLACK,"x")
            tube(f"stem{i}_{j}",.02,.21,(.11,y,h-.10),STEEL)
        for j,b in enumerate((.84-.22*i,-.42-.135*i)):
            tube(f"feed{i}_{j}",.012,.52,(.055,b,.78),STEEL)
            tube(f"union{i}_{j}",.026,.087,(.055,b,.99),BLACK)
        tube(f"meter{i}",.019,.34,(.048,.84-.22*i,1.80),IVORY)
        tube(f"stub{i}",.012,.28,(.05,.84-.22*i,2.20),STEEL)
    tube("supply",.028,.72,(.05,.51,2.34),STEEL,"y")
    tube("common",.022,1.89,(.055,0,.52),STEEL,"y")


def exchanger(model, task, directory):
    box,tube = model.box,model.tube
    third = task["station"] == 3
    center = -.08 if third else -.67
    length = 2.56 if third else 1.42
    box("pad",(1.55,3.55,.16),(.62,0,.08),CONCRETE)
    box("skid",(1.37,3.46,.12),(.62,0,.22),DARK_STEEL)
    for i,(z,r) in enumerate(((1.76,.36),(.70,.205))):
        tube(f"barrel{i}",r,length,(.56,center,z),IVORY,"y")
        for sign in (-1,1):
            y = center+sign*length/2
            tube(f"end{i}_{sign}",r,None,(.56,y,z),IVORY)
            tube(f"ring{i}_{sign}",r+.04,.066,(.56,y,z),STEEL,"y")
            for j in range(16):
                a = math.pi*j/8
                tube(f"bolt{i}_{sign}_{j}",.014,.096,
                     (.56+(r+.019)*math.cos(a),y,z+(r+.019)*math.sin(a)),DARK_STEEL,"y",False)
            box(f"saddle{i}_{sign}",(.23,.10,z-.28),(.56,center+sign*length*.34,(z+.28)/2),STEEL)
        tube(f"relief{i}",.039,.25,(.56,center+.35,z+r+.10),RED)
        tube(f"collar{i}",.068,.05,(.56,center+.35,z+r+.08),RED)
    for j,z in enumerate((1.61,1.91)):
        start = center+length/2
        tube(f"inlet{j}",.107,1.88-start,(.56,(1.88+start)/2,z),GREEN,"y")
        tube(f"joint{j}",.148,.065,(.56,start+.37,z),GREEN,"y")
    tube("riser",.064,2.21,(-.06,1.47,1.385),STEEL)
    tube("header",.06,2.35,(-.06,.31,2.49),STEEL,"y")
    tube("elbow",.065,None,(-.06,1.47,2.49),STEEL)
    tube("return",.065,2.93,(-.06,0,.31),STEEL,"y")
    if third:
        tube("tap",.019,.45,(0,.24,2.27),STEEL)
        tube("cock",.05,.05,(-.03,.24,2.12),GOLD,"x")
        label = Image.new("RGB",(512,104),"#dedbd0")
        ImageDraw.Draw(label).text((256,52),"E1212C",anchor="mm",fill="#962323",
                                   font=ImageFont.truetype("DejaVuSans-Bold.ttf",81))
        plate(model,task,directory,"identifier",label,(.196,-.32,1.76),.63,.128)
    else:
        tube("receiver",.25,1.10,(.63,.56,.86),STEEL)
        tube("dome",.25,None,(.63,.56,1.41),STEEL)
        box("control",(.32,.45,.88),(.46,1.18,.87),IVORY)
        box("screen",(.04,.29,.23),(.29,1.18,.91),BLACK)
        tube("drain",.065,.64,(.02,.73,.60),STEEL)
        tube("bend",.065,.63,(.335,.73,.92),STEEL,"x")
        for i in range(3):
            tube(f"key{i}",.035,.04,(.28,1.07+.11*i,.63),RED,"x")


def shed(model):
    box = model.box
    for i,x in enumerate((-1.65,2.2,6.05)):
        for side in (-1,1):
            y = 3.50*side
            box(f"column{i}_{side}",(.21,.22,5.12),(x,y,2.56),TEAL)
            box(f"foot{i}_{side}",(.46,.46,.31),(x,y,.155),CONCRETE)
            model.part(f"rafter{i}_{side}",("box",{"size":"0.18 3.66 0.22"}),
                       (x,y/2,5.26),BLUE,rpy=(-side*.14,0,0))
        for z in (3.43,4.27,4.98):
            box(f"tie{i}_{z}",(.12,7,.11),(x,0,z),TEAL)
    for side in (-1,1):
        model.part(f"roof{side}",("box",{"size":"8.42 3.9 .095"}),
                   (2.2,side*1.92,5.46),DARK_STEEL,rpy=(-side*.14,0,0))
        for j in range(7):
            y = .26+j*.53
            box(f"purlin{side}_{j}",(8.34,.078,.10),(2.2,side*y,5.63-.141*y),STEEL)
        for j in range(3):
            model.tube(f"service{side}_{j}",.079,7.94,(2.2,side*3.37,3.13+.23*j),
                       (GREEN,STEEL,BLUE)[j],"x")
    for j in range(3):
        model.tube(f"back{j}",.14,7.06,(5.87,0,1.45+.43*j),[STEEL,BLUE,GREEN][j],"y")
    for sign in (-1,1):
        box(f"rear{sign}",(.12,.14,3.2),(5.87,sign*2.5,1.6),BLUE)


def room(model):
    box,tube = model.box,model.tube
    # South entrance, central clear lane. Top surface runs from grade to slab.
    box("slab",(6.8,6.8,RISE),(0,0,RISE/2),CONCRETE)
    run, thickness = 2.8,.075
    pitch = math.atan2(RISE,run)
    model.part("ramp",("box",{"size":f"2.16 {math.hypot(run,RISE)} {thickness}"}),
               (0,-3.4-run/2+thickness/2*math.sin(pitch),RISE/2-thickness/2*math.cos(pitch)),
               (.28,.34,.40),rpy=(pitch,0,0))
    box("roof",(7.16,7.14,.19),(0,0,4.54),CONCRETE)
    for sign in (-1,1):
        box(f"front{sign}",(2.16,.18,4.2),(sign*2.32,-3.31,2.38),IVORY)
        box(f"jamb{sign}",(.13,.22,3.08),(sign*1.23,-3.31,1.82),TEAL)
        box(f"rear{sign}",(1.72,.18,4.2),(sign*2.54,3.31,2.38),IVORY)
        for j,y in enumerate((-2.84,0,2.84)):
            box(f"pier{sign}_{j}",(.20,.94,4.2),(sign*3.3,y,2.38),IVORY)
        for j,(z,h) in enumerate(((.73,.90),(3.98,1.0))):
            box(f"wall{sign}_{j}",(.17,6.55,h),(sign*3.3,0,z),IVORY)
        for j in range(9):
            box(f"louver{sign}_{j}",(.08,.05,2.34),(sign*3.3,-2.4+.6*j,2.33),STEEL)
        box(f"reel{sign}",(.65,.24,.38),(sign*2.08,-3.51,1.56),GREEN)
        for x in (-.21,.21):
            tube(f"hose{sign}_{x}",.021,.64,(sign*2.08+x,-3.55,1.10),BLACK)
        tube(f"loop{sign}",.021,.45,(sign*2.08,-3.55,.78),BLACK,"x")
        box(f"frame{sign}",(.13,.13,4.2),(2.94*sign,2.6,2.38),BLUE)
    for j,x in enumerate((-2.55, 2.55)):
        box(f"upright{j}",(.14,.14,4.22),(x,-2.45,2.39),BLUE)
        box(f"breaker{j}",(.22,.55,.71),(x,2.99,1.86),DARK_STEEL)
        for k in range(3):
            tube(f"switch{j}_{k}",.033,.047,(x-.15+k*.15,2.86,1.89),BLACK,"y")
        tube(f"drop{j}",.09,2.98,(x,-2.17,1.77),STEEL)
        tube(f"feed{j}",.09,5.41,(x,.47,3.23),STEEL,"y")
    box("lintel",(2.52,.18,1.15),(0,-3.31,3.905),IVORY)
    box("rear_sill",(3.38,.18,.85),(0,3.31,.705),IVORY)
    box("rear_head",(3.38,.18,.98),(0,3.31,3.97),IVORY)
    for i in range(7):
        box(f"mullion{i}",(.04,.06,2.39),(-1.53+.51*i,3.31,2.30),STEEL)
    for i,z in enumerate((1.28,2.9,3.22)):
        tube(f"rear_pipe{i}",.087,6.58,(0,3.09,z),GREEN if not i else STEEL,"x")
    for i,y in enumerate((-3.54,-1.91,1.82)):
        tube(f"overhead{i}",.133,6.86,(0,y,3.54),STEEL,"x")
        for x in (-2.6,2.6):
            box(f"hanger{i}_{x}",(.045,.05,.96),(x,y,4.01),DARK_STEEL)


def service_building(model):
    box,tube = model.box,model.tube
    for sign in (-1,1):
        h = 4.25+.48*sign
        box(f"wing{sign}",(5.2,5.7,h),(2.6,sign*2.85,h/2),IVORY)
        box(f"parapet{sign}",(5.65,5.92,.26),(2.6,sign*2.85,h),CONCRETE)
    box("door",(.06,1.04,2.12),(-.03,-1.13,1.66),BLACK)
    box("landing",(1.38,1.54,.60),(-.69,-1.13,.30),CONCRETE)
    for i in range(3):
        box(f"step{i}",(1.27,.34,.45-.15*i),(-.68,-2.07-.34*i,.225-.075*i),CONCRETE)
    for j in range(3):
        tube(f"rail{j}",.029,1,(-1.31,-.44-.71*j,1.1),GOLD)
    for z in (1.10,1.59):
        tube(f"guard{z}",.03,1.5,(-1.31,-1.14,z),GOLD,"y")
    box("cooler",(.35,1,.65),(-.18,-4.22,.85),STEEL)
    tube("fan",.255,.045,(-.37,-4.22,.85),BLACK,"x")
    for i in range(3):
        y = 1.12+1.49*i
        box(f"notice{i}",(.077,1.39,1.11),(-.05,y,1.37),BLUE)
        box(f"paper{i}",(.02,1.31,.87),(-.10,y,1.31),IVORY)
        for j in range(5):
            box(f"rule{i}_{j}",(.01,1.19,.034),(-.114,y,1.6-.14*j),TEAL)


def buildings(stations, directory, ground):
    assets = []
    for number, name, draw, dx, dy, yaw in [
        (2,"service_building",service_building,3,5,90),
        (5,"process_gallery",pipe_gallery,0,5.25,0),
        (3,"exchanger_shed",shed,0,0,87),
        (10,"instrument_room",room,0,0,0)]:
        x,y = stations[number]["xy"]
        model = Urdf(name)
        draw(model)
        model.save(directory/(name+".urdf"))
        assets.append(dict(name=name, urdf=f"assets/{name}.urdf",
                           xyz=[x+dx,y+dy,ground],yaw_deg=yaw))
    return assets


def pipe_gallery(model):
    """Elevated rack seen behind the cabinet and vessel on the approach to point 8."""
    for i,x in enumerate((-6,-2,2,6)):
        for sign in (-1,1):
            model.box(f"post{i}_{sign}",(.16,.16,4.12),(x,sign*.8,2.06),TEAL)
            model.box(f"base{i}_{sign}",(.4,.4,.19),(x,sign*.8,.095),CONCRETE)
        model.box(f"beam{i}",(.16,1.94,.16),(x,0,3.42),BLUE)
        model.box(f"top{i}",(.16,1.94,.16),(x,0,4.12),BLUE)
    for j,color in enumerate((STEEL,GREEN,STEEL,BLUE,IVORY)):
        y = (j-2)*.31
        model.tube(f"span{j}",.12,12.3,(0,y,3.62),color,"x")
        for i in (-5,-1,3):
            model.tube(f"union{j}_{i}",.15,.08,(i,y,3.62),DARK_STEEL,"x")


def inlet(model, task, directory):
    for sign in (-1,1):
        y = 1.34*sign
        model.box(f"column{sign}",(.13,.14,3.63),(.15,y,1.815),TEAL)
        model.tube(f"stand{sign}",.111,2.87,(.53,sign*.94,1.64),GREEN)
        model.tube(f"coupling{sign}",.17,.13,(.53,sign*.94,.69),STEEL)
        model.tube(f"bend{sign}",.13,None,(.53,sign*.94,.48),STEEL)
        model.box(f"pad{sign}",(.53,.46,.36),(.53,sign*.73,.18),CONCRETE)
    model.tube("low",.13,1.89,(.53,0,.48),STEEL,"y")
    model.box("meter_box",(.31,.37,.43),(.52,0,.81),BLUE)
    model.box("display",(.02,.23,.12),(.355,0,.86),BLACK)
    display = Image.new("RGB",(460,240),"#101a1c")
    ImageDraw.Draw(display).text((230,120),str(task["display_value"]),anchor="mm",
                                 font=ImageFont.truetype("DejaVuSansMono.ttf",142),fill="#80ffd7")
    plate(model,task,directory,"inlet_display",display,(.339,0,.86),.23,.12)
    model.box("lintel",(.18,2.91,.14),(.15,0,3.24),TEAL)
    model.box("wall",(.16,3.6,2.56),(1.23,0,1.28),CONCRETE)
    for j,color in enumerate((GREEN,STEEL,BLUE)):
        model.tube(f"main{j}",.105,3.58,(.53,0,3.02+.26*j),color,"y")
    model.box("carrier",(.58,2.88,.11),(.38,0,2.87),BLUE)


def room_line(model, device):
    """Insulated process line and instrument take-off beside the room's panel."""
    tube, box = model.tube, model.box
    box("base",(.59,1.73,.18),(.44,0,.09),CONCRETE)
    tube("process",.167,1.82,(.45,0,.83),STEEL,"y")
    for side in (-1,1):
        y = side*.66
        box(f"rest{side}",(.24,.12,.61),(.45,y,.465),BLUE)
        tube(f"flange{side}",.212,.069,(.45,y,.83),DARK_STEEL,"y")
        tube(f"leg{side}",.116,1.96,(.45,y,1.70),STEEL)
        tube(f"coupling{side}",.16,.09,(.45,y,1.54),STEEL)
    tube("takeoff",.032,.48,(0,0,1.04),STEEL)
    tube("socket",.049,.45,(.225,0,.83),DARK_STEEL,"x")
    tube("isolation",.067,.064,(0,0,1.025),RED)
    if device == 15:
        tube("separator",.235,1.15,(.46,.24,1.64),IVORY)
        tube("head",.255,.073,(.46,.24,2.22),DARK_STEEL)
        tube("neck",.091,.41,(.46,.24,2.43),STEEL)
    else:
        box("switchbox",(.23,.43,.55),(.4,-.32,1.78),STEEL)
        for i in range(2):
            tube(f"button{i}",.034,.045,(.27,-.41+.18*i,1.75),RED if i else GREEN,"x")
    tube("top",.115,1.34,(.45,0,2.66),STEEL,"y")


def leak_asset(directory):
    """A visual-only spill below the inlet elbow, in device 3 local coordinates."""
    model = Urdf("inlet_leak")
    wet = (.15, .24, .27)
    water = (.24, .42, .49)
    shine = (.69, .86, .87)
    for layer, (scale, color) in enumerate(((1.06, wet), (1., water))):
        rows = ["v 0 0 0"]
        for i in range(96):
            angle = math.tau*i/96
            r = scale*(1+.09*math.sin(3*angle)+.055*math.cos(7*angle)+.03*math.sin(11*angle))
            rows.append(f"v {.79*r*math.cos(angle)} {1.16*r*math.sin(angle)} 0")
        for i in range(96):
            rows.append(f"f 1 {i+2} {(i+1)%96+2}")
        filename = f"pool_{layer}.obj"
        (directory/filename).write_text("\n".join(rows)+"\n")
        model.part(f"pool_{layer}", ("mesh", {"filename": filename}),
                   (-.08,.30,.004+.003*layer), color, collision=False)
    for i,(x,y,r) in enumerate([(-.83,-.46,.056),(-.94,.22,.082),(-.75,1.03,.048),
                                (-.84,1.14,.032),(-.91,-.58,.029),(-.38,-.94,.058)]):
        model.tube(f"spot{i}",r,.005,(x,y,.004),wet,collision=False)
    for i,(x,y,z) in enumerate(((.53,.42,.35),(.53,.42,.22),(.53,.42,.10))):
        model.tube(f"drop{i}",.021,None,(x,y,z),shine,collision=False)
    model.tube("jet",.012,.33,(.53,.42,.18),water,collision=False)
    for i,(x,y,length) in enumerate([(-.45,.34,.43),(-.51,.21,.23),(-.29,-.34,.28),
                                     (.04,.83,.20),(-.63,.48,.14),(.19,.08,.23)]):
        model.box(f"glint{i}",(.011,length,.002),(x,y,.010),shine,collision=False)
    model.save(directory/"inlet_leak.urdf")
