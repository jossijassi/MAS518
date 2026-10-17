%% export_urdf_isaac.m
% RobotArm_model (Simscape Multibody) -> URDF for NVIDIA Isaac Sim
%
% - Geometry is taken from the File Solid blocks as they are set in the
%   model right now (ExtGeomFileName), so swapping STL files or robots in
%   the model needs no change here.
% - Links/joints get the names of the model's subsystems/joint blocks.
% - Meshes are copied next to the URDF and referenced with relative paths
%   (no package://), which is what the Isaac Sim URDF importer expects.
% - Every visual also gets a <collision> with the same mesh.
% - Joint effort/velocity limits come from the joint structs in the model
%   workspace (e.g. R_B1B2.tau_max / R_B1B2.omega_max) if they exist.
%
% Run from anywhere; the script works from its own folder (MAS518/Matlab).
% Requires: Robotics System Toolbox, Simscape Multibody
clear; clc;

mdl = "RobotArm_model";

% Fallbacks used when the model does not define a value
defaultLimit    = [-pi pi];   % [rad] or [m], when the joint block has no limits
defaultEffort   = 1e4;        % [N*m] or [N]
defaultVelocity = pi;         % [rad/s] or [m/s]

scriptDir = fileparts(mfilename("fullpath"));
oldDir    = cd(scriptDir);              % model workspace runs RobotArmData/<robot>.m relative to here
cleanup   = onCleanup(@() cd(oldDir));

%% 1) Load model (uses the in-memory version if it is already open)
wasLoaded = bdIsLoaded(mdl);
load_system(mdl);
ws = get_param(mdl, "ModelWorkspace");

robotNm = mdl;
if hasVariable(ws, "robotName"), robotNm = string(getVariable(ws, "robotName")); end
robotNm = sanitize(robotNm);
outDir  = fullfile(scriptDir, "urdf_export", robotNm);
meshDir = fullfile(outDir, "meshes");

%% 2) Simscape -> rigidBodyTree
% Joints that close kinematic loops (e.g. the counterbalance/Cartesian joint)
% are removed; joints with no URDF equivalent become fixed.
[rbt, info] = importrobot(mdl, ConvertJoints="convert-to-fixed", ...
                          BreakChains="remove-joints", DataFormat="column");
showdetails(info)

%% 3) Map every rigidBodyTree body to its Simulink blocks
fsAll = string(find_system(mdl, LookUnderMasks="all", FollowLinks="on", ...
                           ReferenceBlock="sm_lib/Body Elements/File Solid"));

bodies   = string(rbt.BodyNames);
L        = struct("rbt", {}, "name", {}, "solids", {}, "jointBlk", {});
usedFs   = strings(0);
for i = 1:numel(bodies)
    bi  = bodyInfo(info, bodies(i));
    blk = string(bi.BodyBlocks);
    fs  = intersect(blk, fsAll, "stable");
    usedFs = [usedFs; fs(:)]; %#ok<AGROW>
    L(end+1) = struct("rbt", bodies(i), "name", ownerName(blk, mdl, bodies(i)), ...
                      "solids", fs(:), "jointBlk", string(bi.JointBlocks)); %#ok<SAGROW>
end
% The base gets the File Solids that are welded to the world (not in any body)
baseFs = setdiff(fsAll, usedFs, "stable");
L = [struct("rbt", string(rbt.BaseName), "name", ownerName(baseFs, mdl, "base_link"), ...
            "solids", baseFs(:), "jointBlk", ""), L];
names = matlab.lang.makeUniqueStrings([L.name]);
for k = 1:numel(L), L(k).name = names(k); end

%% 4) Export URDF (meshes are handled below, from the model's own files)
if isfolder(outDir), rmdir(outDir, "s"); end
mkdir(meshDir);

ex = urdfExporter(rbt);
ex.RobotName                 = robotNm;
ex.OutputFileName            = fullfile(outDir, robotNm + ".urdf");
ex.ExportMesh                = false;
ex.VisualMeshFileLocation    = "meshes/";
ex.CollisionMeshFileLocation = "meshes/";
writefile(ex);
urdfFile = ex.OutputFileName;

doc   = parseFile(matlab.io.xml.dom.Parser, urdfFile);
robot = doc.getDocumentElement;

%% 5) Links: rename, copy current mesh files, colours, collisions, inertia
linkEls = doc.getElementsByTagName("link");
for i = 0:linkEls.getLength - 1
    E = linkEls.item(i);
    k = find([L.rbt] == string(E.getAttribute("name")), 1);
    if isempty(k), continue; end
    E.setAttribute("name", L(k).name);

    vis = E.getElementsByTagName("visual");
    nV  = vis.getLength;
    for v = 0:nV - 1
        V    = vis.item(v);
        M    = V.getElementsByTagName("mesh");
        if M.getLength == 0, continue; end
        M    = M.item(0);
        fsB  = matchSolid(string(M.getAttribute("filename")), L(k).solids, fsAll);
        src  = solidFile(fsB);
        [~, ~, ext] = fileparts(src);
        dstName = L(k).name + suffix(v, nV) + lower(ext);   % Isaac prefers lower-case extensions
        copyfile(src, fullfile(meshDir, dstName));
        M.setAttribute("filename", "meshes/" + dstName);
        M.setAttribute("scale", strjoin(repmat(compose("%.8g", unitScale(fsB)), 1, 3), " "));

        setMaterial(doc, V, L(k).name + suffix(v, nV), fsB);

        % Collision = copy of the visual (Isaac makes convex hulls/decomposition on import)
        C = doc.createElement("collision");
        for tag = ["origin", "geometry"]
            T = V.getElementsByTagName(tag);
            if T.getLength > 0, C.appendChild(T.item(0).cloneNode(true)); end
        end
        E.appendChild(C);
    end

    % Massless links (the world-welded base): drop the zero inertial,
    % PhysX rejects zero mass/inertia. Fix the base in Isaac instead.
    I = E.getElementsByTagName("inertial");
    if I.getLength > 0
        m = I.item(0).getElementsByTagName("mass");
        if m.getLength > 0 && str2double(string(m.item(0).getAttribute("value"))) <= 0
            E.removeChild(I.item(0));
        end
    end
end

%% 6) Joints: rename, limits, effort and velocity
fprintf("\n%-12s %-10s %10s %10s %10s %10s %10s\n", "joint", "type", "lower", "upper", "effort", "velocity", "home");
jointEls = doc.getElementsByTagName("joint");
for i = 0:jointEls.getLength - 1
    J = jointEls.item(i);
    for tag = ["parent", "child"]
        e = J.getElementsByTagName(tag).item(0);
        k = find([L.rbt] == string(e.getAttribute("link")), 1);
        if ~isempty(k), e.setAttribute("link", L(k).name); end
    end
    child = string(J.getElementsByTagName("child").item(0).getAttribute("link"));
    k     = find([L.name] == child, 1);
    blk   = L(k).jointBlk;
    jName = child + "_joint";
    if strlength(blk) > 0, jName = sanitize(get_param(blk, "Name")); end
    J.setAttribute("name", jName);

    type = string(J.getAttribute("type"));
    if ~any(type == ["revolute", "prismatic", "continuous"]), continue; end

    lim = J.getElementsByTagName("limit");
    if lim.getLength == 0
        lim = doc.createElement("limit"); J.appendChild(lim);
    else
        lim = lim.item(0);
    end
    [lo, up]   = jointLimits(blk, type, defaultLimit);
    [eff, vel] = workspaceLimits(ws, jName, defaultEffort, defaultVelocity);
    lim.setAttribute("lower",    num2str(lo,  "%.8g"));
    lim.setAttribute("upper",    num2str(up,  "%.8g"));
    lim.setAttribute("effort",   num2str(eff, "%.8g"));
    lim.setAttribute("velocity", num2str(vel, "%.8g"));

    home = getBody(rbt, L(k).rbt).Joint.HomePosition;
    fprintf("%-12s %-10s %10.4f %10.4f %10.4g %10.4g %10.4f\n", jName, type, lo, up, eff, vel, home);
end

stripWhitespace(robot);
w = matlab.io.xml.dom.DOMWriter;
w.Configuration.FormatPrettyPrint = true;
writeToFile(w, doc, urdfFile);

%% 7) Sanity check: re-import the written URDF with its meshes
chk = importrobot(urdfFile, MeshPath=meshDir);
showdetails(chk)
figure; show(chk, Frames="on", Collisions="off"); axis equal; title(robotNm, Interpreter="none");

fprintf("\nURDF written to: %s\n", urdfFile);
fprintf("Meshes from the model:\n");
for k = 1:numel(L)
    for s = L(k).solids', fprintf("  %-10s <- %s\n", L(k).name, solidFile(s)); end
end
fprintf(['\nIsaac Sim: File > Import > %s.urdf\n' ...
         '  - Enable "Fix Base Link" / "Static Base" (base link is welded to the world in the model).\n' ...
         '  - Joint drive: Position, set stiffness/damping to taste.\n' ...
         '  - Collision: Convex Decomposition for accurate contact, Convex Hull for speed.\n' ...
         '  - The model starts at the "home" angles above; Isaac starts at 0.\n'], robotNm);

if ~wasLoaded, close_system(mdl, 0); end   % never saves the model

%% --- local functions ---
function s = sanitize(s)
    s = regexprep(string(s), "\W+", "_");
    s = regexprep(s, "^_+|_+$", "");
end

function n = ownerName(blocks, mdl, fallback)
    % Name of the subsystem that holds the body (e.g. "Arm1"), else fallback
    n = sanitize(fallback);
    for b = blocks(:)'
        p = string(get_param(b, "Parent"));
        if p ~= mdl, n = sanitize(get_param(p, "Name")); return; end
    end
end

function s = suffix(v, n)
    if n > 1, s = "_" + v; else, s = ""; end
end

function f = solidFile(blk)
    % Current geometry file of a File Solid, as an absolute path
    f = string(get_param(blk, "ExtGeomFileName"));
    if ~isfile(f)
        p = string(which(f));
        if strlength(p) > 0, f = p; end
    end
    assert(isfile(f), "Geometry file of '%s' not found: %s", blk, f);
    f = string(java.io.File(f).getCanonicalPath());   % resolves "..\.."
end

function blk = matchSolid(meshRef, solids, fsAll)
    % The exporter names the mesh after the source file; find its File Solid
    [~, n] = fileparts(meshRef);
    for pool = {solids, fsAll}
        cand = pool{1};
        hit  = cand(arrayfun(@(b) strcmpi(fileName(b), n), cand));
        if numel(hit) == 1, blk = hit; return; end
        if numel(hit) > 1 && numel(unique(string(arrayfun(@solidFile, hit, UniformOutput=false)))) == 1
            blk = hit(1); return;
        end
    end
    error("Could not match mesh '%s' to a single File Solid. Give the geometry files unique names.", meshRef);
end

function n = fileName(blk)
    [~, n] = fileparts(string(get_param(blk, "ExtGeomFileName")));
end

function s = unitScale(blk)
    s = 1;
    if get_param(blk, "UnitType") ~= "Custom", return; end
    switch string(get_param(blk, "ExtGeomFileUnits"))
        case "m",  s = 1;
        case "cm", s = 0.01;
        case "mm", s = 0.001;
        case "in", s = 0.0254;
        case "ft", s = 0.3048;
        otherwise, warning("Unknown units on %s, using metres.", blk);
    end
end

function setMaterial(doc, V, name, blk)
    % Colour from the File Solid; URDF needs a named material with 4 rgba values
    rgba = [0.5 0.5 0.5 1];
    try
        c = evalParam(blk, "GraphicDiffuseColor");
        rgba(1:min(numel(c), 4)) = c(1:min(numel(c), 4));
        if numel(c) == 3, rgba(4) = evalParam(blk, "GraphicOpacity"); end
    catch
        warning("Could not read the colour of %s, using grey.", blk);
    end
    old = V.getElementsByTagName("material");
    for i = old.getLength - 1:-1:0, V.removeChild(old.item(i)); end
    M = doc.createElement("material");
    M.setAttribute("name", name + "_material");
    C = doc.createElement("color");
    C.setAttribute("rgba", strjoin(compose("%.4g", rgba), " "));
    M.appendChild(C);
    V.appendChild(M);
end

function [lo, up] = jointLimits(blk, type, def)
    % Limits from the Simscape joint block if enabled, else the default
    lo = def(1); up = def(2);
    if type == "continuous" || strlength(blk) == 0, return; end
    if get_param(blk, "LowerLimitSpecify") == "on"
        lo = toSI(evalParam(blk, "LowerLimitBound"), get_param(blk, "LowerLimitBoundUnits"));
    end
    if get_param(blk, "UpperLimitSpecify") == "on"
        up = toSI(evalParam(blk, "UpperLimitBound"), get_param(blk, "UpperLimitBoundUnits"));
    end
end

function v = evalParam(blk, param)
    % Block parameter as a number: literal ("[1 0 0]") or model workspace expression
    s = get_param(blk, param);
    v = str2num(s); %#ok<ST2NM>
    if isempty(v), v = slResolve(s, blk); end
end

function stripWhitespace(node)
    % Remove whitespace-only text nodes so the pretty printer indents cleanly
    kids = node.getChildNodes;
    for i = kids.getLength - 1:-1:0
        c = kids.item(i);
        if c.getNodeType == 3 && strlength(strtrim(string(c.getNodeValue))) == 0
            node.removeChild(c);
        elseif c.getNodeType == 1
            stripWhitespace(c);
        end
    end
end

function v = toSI(v, unit)
    switch string(unit)
        case "deg", v = deg2rad(v);
        case "mm",  v = v / 1000;
        case "cm",  v = v / 100;
    end
end

function [eff, vel] = workspaceLimits(ws, jName, defEff, defVel)
    % Project convention: struct named like the joint block with tau_max / omega_max
    eff = defEff; vel = defVel;
    if ~hasVariable(ws, jName), return; end
    s = getVariable(ws, jName);
    if isstruct(s) && isfield(s, "tau_max"),   eff = s.tau_max;   end
    if isstruct(s) && isfield(s, "omega_max"), vel = s.omega_max; end
end
