"""Rebuild lunar materials with the UE editor Python commandlet."""
import os
import unreal as u

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
prop = u.MaterialProperty


def material(name):
    global mat
    path = "/Game/Lunar/" + name
    if assets.does_asset_exist(path):
        mat = assets.load_asset(path)
        edit.delete_all_material_expressions(mat)
    else:
        mat = u.AssetToolsHelpers.get_asset_tools().create_asset(
            name, "/Game/Lunar", u.Material, u.MaterialFactoryNew())
    return mat


def node(cls, x, y):
    return edit.create_material_expression(mat, cls, x, y)


def shade(slot, code, sources, y=0, scalar=False):
    expr = node(u.MaterialExpressionCustom, -360, y)
    expr.set_editor_property("code", code)
    inputs = []
    for name in sources:
        inp = u.CustomInput()
        inp.set_editor_property("input_name", name)
        inputs.append(inp)
    expr.set_editor_property("inputs", inputs)
    expr.set_editor_property("output_type", u.CustomMaterialOutputType.CMOT_FLOAT1 if scalar
                             else u.CustomMaterialOutputType.CMOT_FLOAT3)
    for name, source in sources.items():
        assert edit.connect_material_expressions(source, "", expr, name), name
    assert edit.connect_material_property(expr, "", slot), slot


def save():
    edit.recompile_material(mat)
    assert assets.save_loaded_asset(mat, False)


path = os.path.abspath(os.path.join(u.Paths.project_dir(), "../build/T_AtlasNAC.tga"))
if os.path.exists(path):
    job = u.AssetImportTask()
    for key, val in dict(filename=path, destination_path="/Game/Lunar", automated=True,
                         replace_existing=True, save=True).items():
        job.set_editor_property(key, val)
    u.AssetToolsHelpers.get_asset_tools().import_asset_tasks([job])
texture = assets.load_asset("/Game/Lunar/T_AtlasNAC")
assert texture
u.LunarAssets.prepare_orbital_texture(texture)
assert assets.save_loaded_asset(texture, False)


def photo():
    src = node(u.MaterialExpressionTextureObject, -960, -210)
    src.set_editor_property("texture", texture)
    src.set_editor_property("sampler_type", u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    return src


# Use the original coordinates only in Atlas mode. Remove large-scale
# illumination with a mip reference, then add unregistered fine-scale grain.
for atlas in [False, True]:
    material("M_Atlas" if atlas else "M_Regolith")
    color = node(u.MaterialExpressionVertexColor, -800, 0)
    world = node(u.MaterialExpressionWorldPosition, -800, 240)
    inputs = {"Tint": color, "Position": world, "NAC": photo()}
    shade(prop.MP_BASE_COLOR, """
float2 p = Position.xy*.01;
float exposed = 0.;
""" + ("""
float2 uv = (float2(2048.66825,2048.98714) + p*float2(1.016431566,1.)/1.7)/4096.;
float2 edge = abs(uv-.5);
float mask = 1.-smoothstep(.29,.495,max(edge.x,edge.y));
float orig = Texture2DSample(NAC,NACSampler,uv).r;
float low = Texture2DSampleLevel(NAC,NACSampler,uv,5.).r;
float pix = max(length(ddx(p)),length(ddy(p)));
float2 outer = .33*abs(frac(p/8640.+.17)*2.-1.)+float2(.015,.028);
float distant = Texture2DSample(NAC,NACSampler,outer).r-Texture2DSampleLevel(NAC,NACSampler,outer,4.).r;
exposed = mask*(1.-smoothstep(12.,48.,pix))*(orig-low)*lerp(1.2,2.65,smoothstep(.21,.68,low))
    + distant*(1.-smoothstep(62.,238.,pix))*(1.85-1.4*mask);
""" if atlas else "") + """
float2 q = float2(.83*p.x+.558*p.y,.83*p.y-.558*p.x);
float pixel = max(length(ddx(p)),length(ddy(p)));
float detail = 0.;
float scale = 880.;
[unroll] for (int i=0; i<5; ++i) {
    // Sample a sunlit section at different frequencies and orientations.
    float2 st = q / scale;
    float2 uv = .24*abs(frac(st)*2.-1.) + float2(.01,.11);
    float fine = Texture2DSampleGrad(NAC,NACSampler,uv,.48*ddx(st),.48*ddy(st)).r;
    float avg = Texture2DSampleGrad(NAC,NACSampler,uv,6.*ddx(st),6.*ddy(st)).r;
    detail += ((fine-.82)*1.27+(fine-avg)*.92)*(1.-smoothstep(.001,.006,pixel/scale));
    scale *= .137;
    q = float2(.89*q.x+.456*q.y,.89*q.y-.456*q.x)+.57;
}
return Tint.rgb * clamp(1.+exposed+detail,.09,2.3);
""", inputs)
    # Surface gradients in world space add fine relief without moving vertices.
    mat.set_editor_property("tangent_space_normal", False)
    normal = node(u.MaterialExpressionVertexNormalWS, -850, 500)
    shade(prop.MP_NORMAL, """
float2 p = Position.xy*.01;
float2 dp = ddx(p), dq = ddy(p);
float pixel = max(length(dp), length(dq));
float height = 0;
float scale = 38.;
[unroll] for(int i=0;i<4;++i) {
    float2 st = p/scale;
    float2 uv = .23*abs(frac(st)*2.-1.)+float2(.015,.15);
    float f = Texture2DSampleGrad(NAC,NACSampler,uv,.46*ddx(st),.46*ddy(st)).r;
    height += scale*.0023*(f-.8)*(1.-smoothstep(.001,.006,pixel/scale));
    scale *= .155;
    p = float2(.8*p.x+.6*p.y,.8*p.y-.6*p.x)+2.;
}
float det = dp.x*dq.y-dp.y*dq.x;
float2 slope = float2(dq.y,-dq.x)*ddx(height)+float2(-dp.y,dp.x)*ddy(height);
slope *= sign(det)/max(1.e-10,abs(det));
return normalize(N-float3(clamp(slope,-.55,.55),0.));
""", {"N": normal, "Position": world, "NAC": inputs["NAC"]}, 260)
    shade(prop.MP_ROUGHNESS, "return .98;", {}, 520, True)
    shade(prop.MP_SPECULAR, "return .04;", {}, 620, True)
    save()

# Soft, streaked ejecta fans. Opacity and motion come from the flight clock.
dust = material("M_Ejecta")
dust.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
dust.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
dust.set_editor_property("two_sided", True)
dust.set_editor_property("disable_depth_test", False)
color = node(u.MaterialExpressionVertexColor, -820, 0)
uv = node(u.MaterialExpressionTextureCoordinate, -820, 200)
shade(prop.MP_EMISSIVE_COLOR, "return C.g*float3(.53,.515,.485);", {"C": color})
shade(prop.MP_OPACITY, """
float2 p = UV*2.-1.;
float a = saturate(1.-dot(p,p));
float g = sin(31.*p.y+7.*C.b+1.5*p.x)*.09 + sin(56.*p.y+23.*C.b)*.05;
return a*a*C.r*(.68+g);
""", {"C": color, "UV": uv}, 240, True)
save()

material("M_Flight")
color = node(u.MaterialExpressionVertexColor, -820, 100)
shade(prop.MP_BASE_COLOR, "return Paint.rgb;", {"Paint": color})
shade(prop.MP_METALLIC, "return Paint.r>Paint.b*2. ? .66 : .19;", {"Paint": color}, 180, True)
shade(prop.MP_ROUGHNESS, "return Paint.r>Paint.b*2. ? .3 : .46;", {"Paint": color}, 335, True)
shade(prop.MP_EMISSIVE_COLOR, "return Paint.rgb*float3(.017,.021,.029);", {"Paint": color}, 500)
save()

plume = material("M_Exhaust")
plume.set_editor_property("blend_mode", u.BlendMode.BLEND_ADDITIVE)
plume.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
plume.set_editor_property("two_sided", True)
color = node(u.MaterialExpressionVertexColor, -820, 0)
normal = node(u.MaterialExpressionPixelNormalWS, -820, 200)
view = node(u.MaterialExpressionCameraVectorWS, -820, 400)
shade(prop.MP_EMISSIVE_COLOR, """
float edge = saturate(abs(dot(normalize(N),normalize(V))));
return Tint.rgb * 1.62 * pow(edge,3.4);
""", {"Tint": color, "N": normal, "V": view})
save()
u.log("Lunar materials generated")
