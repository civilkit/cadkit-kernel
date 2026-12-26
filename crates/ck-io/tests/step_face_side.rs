//! A STEP face on a sphere or a cone has to take the side of its boundary that the file means, not the rest of the
//! surface. Hand-written minimal bodies; each was imported with a wrong volume and no warning.
use ck_io::step::read::read_step;
use std::f64::consts::PI;

const HEAD: &str = "ISO-10303-21;
HEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('t','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
";

fn import(body: &str) -> (f64, Vec<String>) {
    let text = format!("{HEAD}{body}ENDSEC;\nEND-ISO-10303-21;\n");
    let r = read_step(&text).unwrap_or_else(|e| panic!("import failed: {e}"));
    let m = ck_topo::mass::mass_props(&r.body);
    let issues = ck_check::validate(&r.body, 1e-6).iter().map(|i| format!("{} {} {}", i.code, i.entity, i.detail)).collect();
    (m.volume, issues)
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs()
}

fn rotated(items: &[&str], by: usize) -> String {
    (0..items.len()).map(|i| items[(i + by) % items.len()]).collect::<Vec<_>>().join(",")
}

/// A hemisphere with a notch in its rim (the quarter below z = 5 between the meridians at 0 and 90 degrees is gone).
/// Whichever coedge the sphere's loop starts with, a meridian or the rim, the face is the upper part.
#[test]
fn sphere_rim_starting_on_a_meridian() {
    for start in 0..4 {
        let rim = rotated(&["#60", "#61", "#62", "#63"], start);
        let body = format!(
            "#10=CARTESIAN_POINT('',(0.,0.,0.));#11=CARTESIAN_POINT('',(0.,0.,5.));
#12=CARTESIAN_POINT('',(10.,0.,0.));#13=CARTESIAN_POINT('',(8.660254037844386,0.,5.));
#14=CARTESIAN_POINT('',(0.,8.660254037844386,5.));#15=CARTESIAN_POINT('',(0.,10.,0.));
#20=DIRECTION('',(0.,0.,1.));#21=DIRECTION('',(0.,0.,-1.));#22=DIRECTION('',(1.,0.,0.));#23=DIRECTION('',(0.,1.,0.));
#24=DIRECTION('',(0.,-1.,0.));
#30=AXIS2_PLACEMENT_3D('',#10,#20,#22);#31=AXIS2_PLACEMENT_3D('',#10,#24,#22);#32=AXIS2_PLACEMENT_3D('',#11,#20,#22);
#33=AXIS2_PLACEMENT_3D('',#10,#22,#23);#34=AXIS2_PLACEMENT_3D('',#10,#21,#22);#35=AXIS2_PLACEMENT_3D('',#10,#23,#22);
#36=AXIS2_PLACEMENT_3D('',#10,#22,#23);#37=AXIS2_PLACEMENT_3D('',#11,#21,#22);
#40=VERTEX_POINT('',#12);#41=VERTEX_POINT('',#13);#42=VERTEX_POINT('',#14);#43=VERTEX_POINT('',#15);
#44=VERTEX_POINT('',#10);#45=VERTEX_POINT('',#11);
#50=CIRCLE('',#31,10.);#51=CIRCLE('',#32,8.660254037844386);#52=CIRCLE('',#33,10.);#53=CIRCLE('',#30,10.);
#70=VECTOR('',#22,1.);#71=VECTOR('',#23,1.);#72=VECTOR('',#20,1.);#73=DIRECTION('',(1.,0.,0.));
#80=LINE('',#10,#70);#81=LINE('',#11,#70);#82=LINE('',#10,#72);#83=LINE('',#10,#71);#84=LINE('',#11,#71);
#90=EDGE_CURVE('',#40,#41,#50,.T.);#91=EDGE_CURVE('',#41,#42,#51,.T.);#92=EDGE_CURVE('',#43,#42,#52,.T.);
#93=EDGE_CURVE('',#43,#40,#53,.T.);
#94=EDGE_CURVE('',#44,#40,#80,.T.);#95=EDGE_CURVE('',#45,#41,#81,.T.);#96=EDGE_CURVE('',#44,#45,#82,.T.);
#97=EDGE_CURVE('',#44,#43,#83,.T.);#98=EDGE_CURVE('',#45,#42,#84,.T.);
#60=ORIENTED_EDGE('',*,*,#90,.T.);#61=ORIENTED_EDGE('',*,*,#91,.T.);#62=ORIENTED_EDGE('',*,*,#92,.F.);
#63=ORIENTED_EDGE('',*,*,#93,.T.);
#100=SPHERICAL_SURFACE('',#30,10.);#101=PLANE('',#34);#102=PLANE('',#35);#103=PLANE('',#36);#104=PLANE('',#37);
#110=EDGE_LOOP('',({rim}));
#111=ORIENTED_EDGE('',*,*,#93,.F.);#112=ORIENTED_EDGE('',*,*,#97,.F.);#113=ORIENTED_EDGE('',*,*,#94,.T.);
#114=EDGE_LOOP('',(#111,#112,#113));
#115=ORIENTED_EDGE('',*,*,#96,.T.);#116=ORIENTED_EDGE('',*,*,#95,.T.);#117=ORIENTED_EDGE('',*,*,#90,.F.);
#118=ORIENTED_EDGE('',*,*,#94,.F.);
#119=EDGE_LOOP('',(#115,#116,#117,#118));
#120=ORIENTED_EDGE('',*,*,#97,.T.);#121=ORIENTED_EDGE('',*,*,#92,.T.);#122=ORIENTED_EDGE('',*,*,#98,.F.);
#123=ORIENTED_EDGE('',*,*,#96,.F.);
#124=EDGE_LOOP('',(#120,#121,#122,#123));
#125=ORIENTED_EDGE('',*,*,#98,.T.);#126=ORIENTED_EDGE('',*,*,#91,.F.);#127=ORIENTED_EDGE('',*,*,#95,.F.);
#128=EDGE_LOOP('',(#125,#126,#127));
#130=FACE_OUTER_BOUND('',#110,.T.);#131=FACE_OUTER_BOUND('',#114,.T.);#132=FACE_OUTER_BOUND('',#119,.T.);
#133=FACE_OUTER_BOUND('',#124,.T.);#134=FACE_OUTER_BOUND('',#128,.T.);
#140=ADVANCED_FACE('',(#130),#100,.T.);#141=ADVANCED_FACE('',(#131),#101,.T.);#142=ADVANCED_FACE('',(#132),#102,.T.);
#143=ADVANCED_FACE('',(#133),#103,.T.);#144=ADVANCED_FACE('',(#134),#104,.T.);
#150=CLOSED_SHELL('',(#140,#141,#142,#143,#144));#151=MANIFOLD_SOLID_BREP('',#150);
"
        );
        let (vol, issues) = import(&body);
        let want = 2000.0 * PI / 3.0 - PI * (500.0 - 125.0 / 3.0) / 4.0;
        assert!(near(vol, want), "start {start}: volume {vol}, want {want}");
        assert!(issues.is_empty(), "start {start}: {issues:?}");
    }
}

/// A ball with its top sliced off at z = 8. The sphere face has no seam: its only bound is the hole.
#[test]
fn sphere_face_bounded_by_a_hole_only() {
    let body = "#10=CARTESIAN_POINT('',(0.,0.,0.));#11=CARTESIAN_POINT('',(0.,0.,8.));#12=CARTESIAN_POINT('',(6.,0.,8.));
#20=DIRECTION('',(0.,0.,1.));#21=DIRECTION('',(0.,0.,-1.));#22=DIRECTION('',(1.,0.,0.));#23=DIRECTION('',(0.,1.,0.));
#30=AXIS2_PLACEMENT_3D('',#10,#23,#22);#31=AXIS2_PLACEMENT_3D('',#11,#21,#22);#32=AXIS2_PLACEMENT_3D('',#11,#20,#22);
#40=CIRCLE('',#31,6.);#41=VERTEX_POINT('',#12);#42=EDGE_CURVE('',#41,#41,#40,.T.);
#43=SPHERICAL_SURFACE('',#30,10.);#44=PLANE('',#32);
#50=ORIENTED_EDGE('',*,*,#42,.T.);#51=ORIENTED_EDGE('',*,*,#42,.F.);
#52=EDGE_LOOP('',(#50));#53=EDGE_LOOP('',(#51));
#54=FACE_BOUND('',#52,.T.);#55=FACE_OUTER_BOUND('',#53,.T.);
#56=ADVANCED_FACE('',(#54),#43,.T.);#57=ADVANCED_FACE('',(#55),#44,.T.);
#60=CLOSED_SHELL('',(#56,#57));#61=MANIFOLD_SOLID_BREP('',#60);
";
    let (vol, issues) = import(body);
    // the ball less the cap of height 2
    let want = 4000.0 * PI / 3.0 - PI * 4.0 * 28.0 / 3.0;
    assert!(near(vol, want), "volume {vol}, want {want}");
    assert!(issues.is_empty(), "{issues:?}");
}

/// A cone as two half faces through its apex (a drill point), with each face's loop started at each of its coedges.
#[test]
fn half_cones_through_the_apex() {
    for start in 0..3 {
        for x in ["1.,0.,0.", "-1.,0.,0.", "0.,1.,0.", "0.,-1.,0."] {
            let a = rotated(&["#50", "#51", "#52"], start);
            let b = rotated(&["#53", "#54", "#55"], start);
            let body = format!(
                "#10=CARTESIAN_POINT('',(0.,0.,0.));#11=CARTESIAN_POINT('',(5.,0.,0.));#12=CARTESIAN_POINT('',(-5.,0.,0.));
#13=CARTESIAN_POINT('',(0.,0.,10.));
#20=DIRECTION('',(0.,0.,1.));#21=DIRECTION('',(0.,0.,-1.));#22=DIRECTION('',(1.,0.,0.));#23=DIRECTION('',({x}));
#24=DIRECTION('',(-0.4472135954999579,0.,0.8944271909999159));#25=DIRECTION('',(0.4472135954999579,0.,0.8944271909999159));
#30=AXIS2_PLACEMENT_3D('',#10,#20,#22);#31=AXIS2_PLACEMENT_3D('',#10,#21,#23);
#40=CIRCLE('',#30,5.);#41=VERTEX_POINT('',#11);#42=VERTEX_POINT('',#12);#43=VERTEX_POINT('',#13);
#44=VECTOR('',#24,1.);#45=VECTOR('',#25,1.);#46=LINE('',#11,#44);#47=LINE('',#12,#45);
#60=EDGE_CURVE('',#41,#42,#40,.T.);#61=EDGE_CURVE('',#42,#41,#40,.T.);#62=EDGE_CURVE('',#41,#43,#46,.T.);
#63=EDGE_CURVE('',#42,#43,#47,.T.);
#50=ORIENTED_EDGE('',*,*,#60,.T.);#51=ORIENTED_EDGE('',*,*,#63,.T.);#52=ORIENTED_EDGE('',*,*,#62,.F.);
#53=ORIENTED_EDGE('',*,*,#61,.T.);#54=ORIENTED_EDGE('',*,*,#62,.T.);#55=ORIENTED_EDGE('',*,*,#63,.F.);
#56=ORIENTED_EDGE('',*,*,#60,.F.);#57=ORIENTED_EDGE('',*,*,#61,.F.);
#70=CONICAL_SURFACE('',#31,5.,0.4636476090008061);#71=PLANE('',#31);
#80=EDGE_LOOP('',({a}));#81=EDGE_LOOP('',({b}));#82=EDGE_LOOP('',(#56,#57));
#90=FACE_OUTER_BOUND('',#80,.T.);#91=FACE_OUTER_BOUND('',#81,.T.);#92=FACE_OUTER_BOUND('',#82,.T.);
#100=ADVANCED_FACE('',(#90),#70,.T.);#101=ADVANCED_FACE('',(#91),#70,.T.);#102=ADVANCED_FACE('',(#92),#71,.T.);
#110=CLOSED_SHELL('',(#100,#101,#102));#111=MANIFOLD_SOLID_BREP('',#110);
"
            );
            let (vol, issues) = import(&body);
            let want = PI * 250.0 / 3.0;
            assert!(near(vol, want), "start {start} x {x}: volume {vol}, want {want}");
            assert!(issues.is_empty(), "start {start} x {x}: {issues:?}");
        }
    }
}

/// Three quarters of a ball and of a cone as our own export writes a 270 degree revolve: the curved face passes through
/// both poles, or through the apex with a jump there that is not half a turn.
#[test]
fn partial_revolves_read_back_whole() {
    let sphere = "#1=APPLICATION_CONTEXT('core data for automotive mechanical design processes');
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);
#3=PRODUCT_CONTEXT('',#1,'mechanical');
#4=PRODUCT('p','p','',(#3));
#5=PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#4));
#6=PRODUCT_DEFINITION_FORMATION('','',#4);
#7=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#8=PRODUCT_DEFINITION('design','',#6,#7);
#9=PRODUCT_DEFINITION_SHAPE('','',#8);
#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#11=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#12=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
#13=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#10,'distance_accuracy_value','confusion accuracy');
#14=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#13))GLOBAL_UNIT_ASSIGNED_CONTEXT((#10,#11,#12))REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'));
#15=CARTESIAN_POINT('',(0.,0.,0.));
#16=DIRECTION('',(0.,0.,1.));
#17=DIRECTION('',(1.,0.,0.));
#18=AXIS2_PLACEMENT_3D('',#15,#16,#17);
#19=CARTESIAN_POINT('',(0.,0.,0.));
#20=DIRECTION('',(-0.6604972249659864,-0.42166071284786216,-0.6212452487165308));
#21=DIRECTION('',(0.24567361429657306,0.6604972249659861,-0.7094983375954381));
#22=AXIS2_PLACEMENT_3D('',#19,#20,#21);
#23=PLANE('',#22);
#24=CARTESIAN_POINT('',(-7.094983375954378,6.212452487165309,3.3266567285556468));
#25=VERTEX_POINT('',#24);
#26=CARTESIAN_POINT('',(7.094983375954378,-6.212452487165309,-3.3266567285556468));
#27=VERTEX_POINT('',#26);
#28=CARTESIAN_POINT('',(0.,0.,0.));
#29=DIRECTION('',(-0.6604972249659862,-0.42166071284786183,-0.6212452487165311));
#30=DIRECTION('',(-0.7094983375954379,0.621245248716531,0.33266567285556475));
#31=AXIS2_PLACEMENT_3D('',#28,#29,#30);
#32=CIRCLE('',#31,9.999999999999998);
#33=EDGE_CURVE('',#25,#27,#32,.T.);
#34=ORIENTED_EDGE('',*,*,#33,.T.);
#35=CARTESIAN_POINT('',(7.094983375954378,-6.212452487165309,-3.3266567285556468));
#36=VECTOR('',#30,1.);
#37=LINE('',#35,#36);
#38=EDGE_CURVE('',#27,#25,#37,.T.);
#39=ORIENTED_EDGE('',*,*,#38,.T.);
#40=EDGE_LOOP('',(#34,#39));
#41=FACE_OUTER_BOUND('',#40,.T.);
#42=ADVANCED_FACE('',(#41),#23,.T.);
#43=CARTESIAN_POINT('',(0.,0.,0.));
#44=DIRECTION('',(-0.2456736142965734,-0.6604972249659863,0.7094983375954379));
#45=DIRECTION('',(-0.6604972249659862,-0.4216607128478619,-0.621245248716531));
#46=AXIS2_PLACEMENT_3D('',#43,#44,#45);
#47=PLANE('',#46);
#48=ORIENTED_EDGE('',*,*,#38,.F.);
#49=CARTESIAN_POINT('',(0.,0.,0.));
#50=DIRECTION('',(-0.24567361429657306,-0.6604972249659861,0.7094983375954381));
#51=DIRECTION('',(-0.7094983375954379,0.621245248716531,0.3326656728555648));
#52=AXIS2_PLACEMENT_3D('',#49,#50,#51);
#53=CIRCLE('',#52,9.999999999999998);
#54=EDGE_CURVE('',#25,#27,#53,.T.);
#55=ORIENTED_EDGE('',*,*,#54,.F.);
#56=EDGE_LOOP('',(#48,#55));
#57=FACE_OUTER_BOUND('',#56,.T.);
#58=ADVANCED_FACE('',(#57),#47,.F.);
#59=CARTESIAN_POINT('',(0.,0.,0.));
#60=DIRECTION('',(0.7094983375954379,-0.621245248716531,-0.33266567285556475));
#61=DIRECTION('',(0.24567361429657322,0.6604972249659862,-0.7094983375954381));
#62=AXIS2_PLACEMENT_3D('',#59,#60,#61);
#63=SPHERICAL_SURFACE('',#62,10.);
#64=ORIENTED_EDGE('',*,*,#54,.T.);
#65=ORIENTED_EDGE('',*,*,#33,.F.);
#66=EDGE_LOOP('',(#64,#65));
#67=FACE_BOUND('',#66,.T.);
#68=ADVANCED_FACE('',(#67),#63,.T.);
#69=CLOSED_SHELL('',(#42,#58,#68));
#70=MANIFOLD_SOLID_BREP('p',#69);
#71=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#70,#18),#14);
#72=SHAPE_DEFINITION_REPRESENTATION(#9,#71);
";
    let cone = "#1=APPLICATION_CONTEXT('core data for automotive mechanical design processes');
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);
#3=PRODUCT_CONTEXT('',#1,'mechanical');
#4=PRODUCT('p','p','',(#3));
#5=PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#4));
#6=PRODUCT_DEFINITION_FORMATION('','',#4);
#7=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#8=PRODUCT_DEFINITION('design','',#6,#7);
#9=PRODUCT_DEFINITION_SHAPE('','',#8);
#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#11=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#12=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
#13=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#10,'distance_accuracy_value','confusion accuracy');
#14=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#13))GLOBAL_UNIT_ASSIGNED_CONTEXT((#10,#11,#12))REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'));
#15=CARTESIAN_POINT('',(0.,0.,0.));
#16=DIRECTION('',(0.,0.,1.));
#17=DIRECTION('',(1.,0.,0.));
#18=AXIS2_PLACEMENT_3D('',#15,#16,#17);
#19=CARTESIAN_POINT('',(0.,0.,0.));
#20=DIRECTION('',(0.,-1.,0.));
#21=AXIS2_PLACEMENT_3D('',#19,#20,#17);
#22=PLANE('',#21);
#23=CARTESIAN_POINT('',(0.,0.,0.));
#24=VERTEX_POINT('',#23);
#25=CARTESIAN_POINT('',(8.,0.,0.));
#26=VERTEX_POINT('',#25);
#27=CARTESIAN_POINT('',(0.,0.,0.));
#28=VECTOR('',#17,1.);
#29=LINE('',#27,#28);
#30=EDGE_CURVE('',#24,#26,#29,.T.);
#31=ORIENTED_EDGE('',*,*,#30,.T.);
#32=CARTESIAN_POINT('',(0.,0.,12.));
#33=VERTEX_POINT('',#32);
#34=CARTESIAN_POINT('',(8.,0.,0.));
#35=DIRECTION('',(-0.5547001962252291,0.,0.8320502943378437));
#36=VECTOR('',#35,1.);
#37=LINE('',#34,#36);
#38=EDGE_CURVE('',#26,#33,#37,.T.);
#39=ORIENTED_EDGE('',*,*,#38,.T.);
#40=CARTESIAN_POINT('',(0.,0.,12.));
#41=DIRECTION('',(0.,0.,-1.));
#42=VECTOR('',#41,1.);
#43=LINE('',#40,#42);
#44=EDGE_CURVE('',#33,#24,#43,.T.);
#45=ORIENTED_EDGE('',*,*,#44,.T.);
#46=EDGE_LOOP('',(#31,#39,#45));
#47=FACE_OUTER_BOUND('',#46,.T.);
#48=ADVANCED_FACE('',(#47),#22,.T.);
#49=CARTESIAN_POINT('',(0.,0.,0.));
#50=DIRECTION('',(-1.,1.8369701987210297E-16,0.));
#51=DIRECTION('',(-1.8369701987210297E-16,-1.,0.));
#52=AXIS2_PLACEMENT_3D('',#49,#50,#51);
#53=PLANE('',#52);
#54=ORIENTED_EDGE('',*,*,#44,.F.);
#55=CARTESIAN_POINT('',(-1.4695761589768238E-15,-8.,0.));
#56=VERTEX_POINT('',#55);
#57=CARTESIAN_POINT('',(-1.4695761589768238E-15,-8.,0.));
#58=DIRECTION('',(1.0189677296904533E-16,0.5547001962252291,0.8320502943378437));
#59=VECTOR('',#58,1.);
#60=LINE('',#57,#59);
#61=EDGE_CURVE('',#56,#33,#60,.T.);
#62=ORIENTED_EDGE('',*,*,#61,.F.);
#63=CARTESIAN_POINT('',(0.,0.,0.));
#64=VECTOR('',#51,1.);
#65=LINE('',#63,#64);
#66=EDGE_CURVE('',#24,#56,#65,.T.);
#67=ORIENTED_EDGE('',*,*,#66,.F.);
#68=EDGE_LOOP('',(#54,#62,#67));
#69=FACE_OUTER_BOUND('',#68,.T.);
#70=ADVANCED_FACE('',(#69),#53,.F.);
#71=CARTESIAN_POINT('',(0.,0.,0.));
#72=AXIS2_PLACEMENT_3D('',#71,#16,#17);
#73=PLANE('',#72);
#74=ORIENTED_EDGE('',*,*,#66,.T.);
#75=CARTESIAN_POINT('',(0.,0.,0.));
#76=AXIS2_PLACEMENT_3D('',#75,#16,#17);
#77=CIRCLE('',#76,8.);
#78=EDGE_CURVE('',#26,#56,#77,.T.);
#79=ORIENTED_EDGE('',*,*,#78,.F.);
#80=ORIENTED_EDGE('',*,*,#30,.F.);
#81=EDGE_LOOP('',(#74,#79,#80));
#82=FACE_OUTER_BOUND('',#81,.T.);
#83=ADVANCED_FACE('',(#82),#73,.F.);
#84=CARTESIAN_POINT('',(0.,0.,0.));
#85=DIRECTION('',(0.,0.,-1.));
#86=AXIS2_PLACEMENT_3D('',#84,#85,#17);
#87=CONICAL_SURFACE('',#86,8.,0.5880026035475675);
#88=ORIENTED_EDGE('',*,*,#78,.T.);
#89=ORIENTED_EDGE('',*,*,#61,.T.);
#90=ORIENTED_EDGE('',*,*,#38,.F.);
#91=EDGE_LOOP('',(#88,#89,#90));
#92=FACE_BOUND('',#91,.T.);
#93=ADVANCED_FACE('',(#92),#87,.T.);
#94=CLOSED_SHELL('',(#48,#70,#83,#93));
#95=MANIFOLD_SOLID_BREP('p',#94);
#96=ADVANCED_BREP_SHAPE_REPRESENTATION('p',(#95,#18),#14);
#97=SHAPE_DEFINITION_REPRESENTATION(#9,#96);
";
    for (body, want) in [(sphere, 1000.0 * PI), (cone, 192.0 * PI)] {
        let text = format!("ISO-10303-21;\nHEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('t','',(''),(''),'','','');FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n{body}ENDSEC;\nEND-ISO-10303-21;\n");
        let r = read_step(&text).unwrap_or_else(|e| panic!("import failed: {e}"));
        let vol = ck_topo::mass::mass_props(&r.body).volume;
        assert!(near(vol, want), "volume {vol}, want {want}");
        let issues = ck_check::validate(&r.body, 1e-6);
        assert!(issues.is_empty(), "{:?}", issues.iter().map(|i| i.code).collect::<Vec<_>>());
    }
}

/// A patch of a cone with a window in it: the face's side is the outer bound's, in whichever order the file lists the bounds.
#[test]
fn cone_face_with_the_hole_listed_first() {
    // the cone of radius 5 at z = 0 with its apex at z = 10; (angle in degrees, height) to a point on it
    let at = |deg: f64, z: f64| {
        let (r, a) = (5.0 - z / 2.0, deg.to_radians());
        format!("({:.15},{:.15},{:.15})", r * a.cos(), r * a.sin(), z)
    };
    let patch = |base: u32, a0: f64, a1: f64, z0: f64, z1: f64| {
        let p = base;
        let corners = [(a0, z0), (a1, z0), (a1, z1), (a0, z1)];
        let mut s = String::new();
        for (k, (a, z)) in corners.iter().enumerate() {
            s += &format!("#{}=CARTESIAN_POINT('',{});#{}=VERTEX_POINT('',#{});", p + k as u32, at(*a, *z), p + 4 + k as u32, p + k as u32);
        }
        s += &format!("#{}=CARTESIAN_POINT('',(0.,0.,{z0}));#{}=CARTESIAN_POINT('',(0.,0.,{z1}));", p + 8, p + 9);
        s += &format!("#{}=AXIS2_PLACEMENT_3D('',#{},#20,#22);#{}=AXIS2_PLACEMENT_3D('',#{},#20,#22);", p + 10, p + 8, p + 11, p + 9);
        s += &format!("#{}=CIRCLE('',#{},{});#{}=CIRCLE('',#{},{});", p + 12, p + 10, 5.0 - z0 / 2.0, p + 13, p + 11, 5.0 - z1 / 2.0);
        for (k, a) in [a1, a0].iter().enumerate() {
            let (c, n) = (a.to_radians().cos(), a.to_radians().sin());
            let len = 1.25f64.sqrt();
            s += &format!(
                "#{d}=DIRECTION('',({:.15},{:.15},{:.15}));#{v}=VECTOR('',#{d},1.);#{l}=LINE('',#{q},#{v});",
                -0.5 * c / len,
                -0.5 * n / len,
                1.0 / len,
                d = p + 14 + k as u32,
                v = p + 16 + k as u32,
                l = p + 18 + k as u32,
                q = if k == 0 { p + 1 } else { p }
            );
        }
        s += &format!("#{}=EDGE_CURVE('',#{},#{},#{},.T.);", p + 20, p + 4, p + 5, p + 12);
        s += &format!("#{}=EDGE_CURVE('',#{},#{},#{},.T.);", p + 21, p + 5, p + 6, p + 18);
        s += &format!("#{}=EDGE_CURVE('',#{},#{},#{},.T.);", p + 22, p + 7, p + 6, p + 13);
        s += &format!("#{}=EDGE_CURVE('',#{},#{},#{},.T.);", p + 23, p + 4, p + 7, p + 19);
        s
    };
    let lp = |base: u32, id: u32, hole: bool| {
        let dirs = if hole { [(23, ".T."), (22, ".T."), (21, ".F."), (20, ".F.")] } else { [(20, ".T."), (21, ".T."), (22, ".F."), (23, ".F.")] };
        let mut s = String::new();
        for (k, (e, d)) in dirs.iter().enumerate() {
            s += &format!("#{}=ORIENTED_EDGE('',*,*,#{},{d});", id + 1 + k as u32, base + e);
        }
        s + &format!("#{id}=EDGE_LOOP('',(#{},#{},#{},#{}));", id + 1, id + 2, id + 3, id + 4)
    };
    for bounds in ["#500,#501", "#501,#500"] {
        let body = format!(
            "#10=CARTESIAN_POINT('',(0.,0.,0.));#20=DIRECTION('',(0.,0.,1.));#21=DIRECTION('',(0.,0.,-1.));#22=DIRECTION('',(1.,0.,0.));
#30=AXIS2_PLACEMENT_3D('',#10,#21,#22);#31=CONICAL_SURFACE('',#30,5.,0.4636476090008061);
{}{}{}{}#500=FACE_BOUND('',#300,.T.);#501=FACE_BOUND('',#400,.T.);
#600=ADVANCED_FACE('',({bounds}),#31,.T.);#601=OPEN_SHELL('',(#600));#602=SHELL_BASED_SURFACE_MODEL('',(#601));
",
            patch(100, 0.0, 90.0, 0.0, 6.0),
            patch(200, 30.0, 60.0, 2.0, 4.0),
            lp(100, 300, false),
            lp(200, 400, true),
        );
        let text = format!("{HEAD}{body}ENDSEC;\nEND-ISO-10303-21;\n");
        let r = read_step(&text).unwrap_or_else(|e| panic!("{bounds}: {e}"));
        let f = r.body.face_ids().next().expect("face");
        assert!(r.body.face(f).sense, "{bounds}: the face was turned over");
    }
}
