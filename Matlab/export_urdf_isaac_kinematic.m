%% export_urdf_isaac_kinematic.m
% RobotArm_model (Simscape Multibody) -> kinematic URDF for NVIDIA Isaac Sim
%
% Isaac Sim is only used to render camera/lidar data. The dynamics run in
% Simulink, which streams the joint angles to Isaac over ROS 2
% (sensor_msgs/JointState, joint names = the joint block names, e.g. R_B1B2).
% Isaac only has to follow those angles, so this URDF:
%   - has no <collision> (the arm cannot be blocked by the scene; RTX
%     lidar and cameras see the visual meshes)
%   - uses huge effort/velocity limits so the drives track without saturating
%   - never clips the Simulink motion: joint limits only where the model has them
%   - adds a fixed, massless frame at the tool point (and at any other open
%     connection port on the last link) to mount the sensors on
%
% Geometry is taken from the File Solid blocks as they are set in the model
% right now (ExtGeomFileName), so other STL files or robots need no change here.
%
% Run from anywhere; the script works from its own folder (MAS518/Matlab).
% Requires: Robotics System Toolbox, Simscape Multibody
clear; clc;

mdl = "RobotArm_model";

includeCollision = false;     % true: add collision meshes (copies of the visuals)
jointEffort      = 1e6;       % [N*m] or [N]  - drive never saturates
jointVelocity    = 1e3;       % [rad/s] or [m/s]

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
outDir  = fullfile(scriptDir, "urdf_export", robotNm + "_kinematic");
meshDir = fullfile(outDir, "meshes");

%% 2) Simscape -> rigidBodyTree
% Joints that close kinematic loops (e.g. the Cartesian joint) are removed;
% joints with no URDF equivalent become fixed.
[rbt, info] = importrobot(mdl, ConvertJoints="convert-to-fixed", ...
                          BreakChains="remove-joints", DataFormat="column");
showdetails(info)

%% 3) Map every rigidBodyTree body to its Simulink blocks
fsAll = string(find_system(mdl, LookUnderMasks="all", FollowLinks="on", ...
                           ReferenceBlock="sm_lib/Body Elements/File Solid"));

bodies = string(rbt.BodyNames);
L      = struct("rbt", {}, "name", {}, "sys", {}, "solids", {}, "jointBlk", {});
usedFs = strings(0);
for i = 1:numel(bodies)
    bi  = bodyInfo(info, bodies(i));
    blk = string(bi.BodyBlocks);
    fs  = intersect(blk, fsAll, "stable");
    usedFs = [usedFs; fs(:)]; %#ok<AGROW>
    [nm, sys] = owner(blk, mdl, bodies(i));
    L(end+1) = struct("rbt", bodies(i), "name", nm, "sys", sys, ...
                      "solids", fs(:), "jointBlk", string(bi.JointBlocks)); %#ok<SAGROW>
end
% The base gets the File Solids that are welded to the world (not in any body)
baseFs = setdiff(fsAll, usedFs, "stable");
[nm, sys] = owner(baseFs, mdl, "base_link");
L = [struct("rbt", string(rbt.BaseName), "name", nm, "sys", sys, ...
            "solids", baseFs(:), "jointBlk", ""), L];
names = matlab.lang.makeUniqueStrings([L.name]);
for k = 1:numel(L), L(k).name = names(k); end

%% 4) Tool frames: open ports on the last link(s), traced through Rigid Transforms
treeJoints = [L.jointBlk];
frames = struct("name", {}, "parent", {}, "T", {});
for k = 1:numel(L)
    if k == 1 || strlength(L(k).sys) == 0 || ~isempty(getBody(rbt, L(k).rbt).Children), continue; end
    for p = toolPorts(L(k).sys, treeJoints)'
        try
            T = traceToBody(p, L(k));
            frames(end+1) = struct("name", sanitize(get_param(p, "Name")), ...
                                   "parent", L(k).name, "T", T); %#ok<SAGROW>
        catch e
            warning("Skipped frame %s: %s", p, e.message);
        end
    end
end

%% 5) Export URDF (meshes are handled below, from the model's own files)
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

%% 6) Links: rename, copy current mesh files, colours, inertia
linkEls = doc.getElementsByTagName("link");
for i = 0:linkEls.getLength - 1
    E = linkEls.item(i);
    k = find([L.rbt] == string(E.getAttribute("name")), 1);
    if isempty(k), continue; end
    E.setAttribute("name", L(k).name);

    vis = E.getElementsByTagName("visual");
    nV  = vis.getLength;
    for v = 0:nV - 1
        V   = vis.item(v);
        M   = V.getElementsByTagName("mesh");
        if M.getLength == 0, continue; end
        M   = M.item(0);
        fsB = matchSolid(string(M.getAttribute("filename")), L(k).solids, fsAll);
        src = solidFile(fsB);
        [~, ~, ext] = fileparts(src);
        dstName = L(k).name + suffix(v, nV) + lower(ext);   % Isaac prefers lower-case extensions
        copyfile(src, fullfile(meshDir, dstName));
        M.setAttribute("filename", "meshes/" + dstName);
        M.setAttribute("scale", strjoin(repmat(compose("%.8g", unitScale(fsB)), 1, 3), " "));

        setMaterial(doc, V, L(k).name + suffix(v, nV), fsB);

        if includeCollision
            C = doc.createElement("collision");
            for tag = ["origin", "geometry"]
                T = V.getElementsByTagName(tag);
                if T.getLength > 0, C.appendChild(T.item(0).cloneNode(true)); end
            end
            E.appendChild(C);
        end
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

%% 7) Joints: rename, limits, effort and velocity
fprintf("\n%-12s %-11s %10s %10s %10s\n", "joint", "type", "lower", "upper", "home");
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
    [lo, up] = jointLimits(blk);
    if type == "revolute" && all(isinf([lo up]))
        type = "continuous";                    % no limits in the model -> never clip
        J.setAttribute("type", type);
    end
    lim.removeAttribute("lower");
    lim.removeAttribute("upper");
    if type ~= "continuous"
        lo = max(lo, -1e3); up = min(up, 1e3);  % one-sided limit -> finite for URDF
        lim.setAttribute("lower", num2str(lo, "%.8g"));
        lim.setAttribute("upper", num2str(up, "%.8g"));
    end
    lim.setAttribute("effort",   num2str(jointEffort,   "%.8g"));
    lim.setAttribute("velocity", num2str(jointVelocity, "%.8g"));

    home = getBody(rbt, L(k).rbt).Joint.HomePosition;
    fprintf("%-12s %-11s %10.4f %10.4f %10.4f\n", jName, type, lo, up, home);
end

%% 8) Tool frames as massless links on fixed joints
for f = frames
    F = doc.createElement("link");
    F.setAttribute("name", f.name);
    robot.appendChild(F);

    J = doc.createElement("joint");
    J.setAttribute("name", f.name + "_joint");
    J.setAttribute("type", "fixed");
    O = doc.createElement("origin");
    O.setAttribute("xyz", strjoin(compose("%.8f", tform2trvec(f.T)), " "));
    O.setAttribute("rpy", strjoin(compose("%.8f", flip(tform2eul(f.T, "ZYX"))), " "));
    J.appendChild(O);
    P = doc.createElement("parent"); P.setAttribute("link", f.parent); J.appendChild(P);
    C = doc.createElement("child");  C.setAttribute("link", f.name);   J.appendChild(C);
    robot.appendChild(J);
end

stripWhitespace(robot);
w = matlab.io.xml.dom.DOMWriter;
w.Configuration.FormatPrettyPrint = true;
writeToFile(w, doc, urdfFile);

%% 9) Sanity check: re-import the written URDF and compare the tool point
chk = importrobot(urdfFile, MeshPath=meshDir, DataFormat="column");
showdetails(chk)
for f = frames
    % Same joint angles (all zero) in both trees -> tool frame must coincide with the model
    q    = zeros(size(homeConfiguration(rbt)));
    qChk = zeros(size(homeConfiguration(chk)));
    Tm   = getTransform(rbt, q, getBody(rbt, L([L.name] == f.parent).rbt).Name) * f.T;
    Tu   = getTransform(chk, qChk, f.name);
    fprintf("Frame %-8s on %-8s at [%s] m  (check vs model: %.2e)\n", f.name, f.parent, ...
            strjoin(compose("%.4f", tform2trvec(Tu)), " "), norm(Tu - Tm, "fro"));
end
figure; show(chk, Frames="on"); axis equal; title(robotNm, Interpreter="none");

fprintf("\nURDF written to: %s\n", urdfFile);
fprintf("Meshes from the model:\n");
for k = 1:numel(L)
    for s = L(k).solids', fprintf("  %-10s <- %s\n", L(k).name, solidFile(s)); end
end
fprintf(['\nIsaac Sim: File > Import > %s.urdf\n' ...
         '  - "Fix Base Link" / "Static Base": on\n' ...
         '  - "Merge Fixed Joints": off (keeps the tool frame as its own prim for the sensors)\n' ...
         '  - Joint drive: Position, high stiffness (e.g. 1e7) and damping (e.g. 1e5)\n' ...
         '  - Mount camera/lidar under the tool frame prim\n' ...
         '  - ROS 2: OmniGraph "ROS2 Subscribe Joint State" -> "Articulation Controller"\n' ...
         '    (Simulink publishes sensor_msgs/JointState with the joint names above)\n'], robotNm);

if ~wasLoaded, close_system(mdl, 0); end   % never saves the model

%% --- local functions ---
function s = sanitize(s)
    s = regexprep(string(s), "\W+", "_");
    s = regexprep(s, "^_+|_+$", "");
end

function [n, sys] = owner(blocks, mdl, fallback)
    % Subsystem that holds the body (e.g. "Arm1"), else fallback name
    n = sanitize(fallback); sys = "";
    for b = blocks(:)'
        p = string(get_param(b, "Parent"));
        if p ~= mdl, n = sanitize(get_param(p, "Name")); sys = p; return; end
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
    s = toSI(1, get_param(blk, "ExtGeomFileUnits"));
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

function [lo, up] = jointLimits(blk)
    % Limits from the Simscape joint block if enabled, else unlimited
    lo = -inf; up = inf;
    if strlength(blk) == 0, return; end
    if get_param(blk, "LowerLimitSpecify") == "on"
        lo = toSI(evalParam(blk, "LowerLimitBound"), get_param(blk, "LowerLimitBoundUnits"));
    end
    if get_param(blk, "UpperLimitSpecify") == "on"
        up = toSI(evalParam(blk, "UpperLimitBound"), get_param(blk, "UpperLimitBoundUnits"));
    end
end

function v = toSI(v, unit)
    switch string(unit)
        case {"m", "rad"}, % already SI
        case "deg", v = deg2rad(v);
        case "mm",  v = v / 1000;
        case "cm",  v = v / 100;
        case "in",  v = v * 0.0254;
        case "ft",  v = v * 0.3048;
        otherwise, error("Unsupported unit '%s'.", unit);
    end
end

function v = evalParam(blk, param)
    % Block parameter as a number: literal ("[1 0 0]") or model workspace expression
    s = char(get_param(blk, param));
    if ~isempty(regexp(s, "^[\d\s.,;eE+\-\[\]]+$", "once"))
        v = str2num(s); %#ok<ST2NM>
    else
        v = slResolve(s, char(blk));
    end
end

function ports = toolPorts(sys, treeJoints)
    % Connection ports of a body subsystem that are not part of the joint chain
    ports = strings(0, 1);
    pc    = get_param(sys, "PortConnectivity");
    inner = string(find_system(sys, SearchDepth=1, BlockType="PMIOPort"));
    for p = inner'
        side = "LConn"; if get_param(p, "Side") == "Right", side = "RConn"; end
        c = pc(string({pc.Type}) == side + get_param(p, "Port"));
        dst = strings(0);
        if ~isempty(c) && ~isempty(c.DstBlock), dst = string(getfullname(c.DstBlock)); end
        if ~any(ismember(dst, treeJoints)), ports(end+1, 1) = p; end %#ok<AGROW>
    end
end

function T = traceToBody(port, Lk)
    % Follow Rigid Transforms from a port to the body frame (File Solid / joint port)
    T = eye(4); prev = port; cur = port; visited = port;
    for step = 1:50
        nxt = setdiff(neighbours(cur, prev), visited, "stable");
        isBody = ismember(nxt, Lk.solids) | ...
                 arrayfun(@(b) get_param(b, "BlockType") == "PMIOPort", nxt);
        if any(isBody), return; end             % reached the body's reference frame
        isRT = arrayfun(@(b) regexprep(string(get_param(b, "ReferenceBlock")), "\s+", " ") == ...
                             "sm_lib/Frames and Transforms/Rigid Transform", nxt);
        assert(nnz(isRT) == 1, "no single Rigid Transform chain from %s", port);
        rt = nxt(isRT);
        Tbf = rigidTransform(rt);
        if any(neighbours(rt, "", "LConn") == cur)  % entered on the base side
            T = Tbf \ T;
        else                                         % entered on the follower side
            T = Tbf * T;
        end
        visited(end+1) = rt; %#ok<AGROW>
        prev = cur; cur = rt;
    end
    error("frame chain too long from %s", port);
end

function n = neighbours(blk, prev, side)
    % Blocks connected to blk (optionally only on one side), excluding prev
    pc = get_param(blk, "PortConnectivity");
    n  = strings(0, 1);
    for c = pc'
        if nargin > 2 && ~startsWith(c.Type, side), continue; end
        if isempty(c.DstBlock), continue; end
        d = string(getfullname(c.DstBlock));
        n = [n; d(:)]; %#ok<AGROW>
    end
    n = setdiff(unique(n, "stable"), [prev blk], "stable");
end

function T = rigidTransform(blk)
    % Pose of the follower frame (F) in the base frame (B) of a Rigid Transform
    R = eye(3);
    switch string(get_param(blk, "RotationMethod"))
        case "None"
        case "StandardAxis"
            R = axang2rotm([axisVec(get_param(blk, "RotationStandardAxis")) ...
                            toSI(evalParam(blk, "RotationAngle"), get_param(blk, "RotationAngleUnits"))]);
        case "ArbitraryAxis"
            a = evalParam(blk, "RotationArbitraryAxis");
            R = axang2rotm([a(:)'/norm(a) toSI(evalParam(blk, "RotationAngle"), get_param(blk, "RotationAngleUnits"))]);
        case "RotationSequence"
            ang = toSI(evalParam(blk, "RotationSequenceAngles"), get_param(blk, "RotationSequenceAnglesUnits"));
            seq = char(get_param(blk, "RotationSequence"));
            Rs  = arrayfun(@(i) axang2rotm([axisVec(seq(i)) ang(i)]), 1:3, UniformOutput=false);
            if get_param(blk, "RotationSequenceAxes") == "FollowerAxes"
                R = Rs{1} * Rs{2} * Rs{3};
            else
                R = Rs{3} * Rs{2} * Rs{1};
            end
        case "RotationMatrix"
            R = evalParam(blk, "RotationMatrix");
        otherwise
            error("rotation method '%s' in %s is not supported", get_param(blk, "RotationMethod"), blk);
    end
    p = [0 0 0];
    switch string(get_param(blk, "TranslationMethod"))
        case "None"
        case "Cartesian"
            p = toSI(evalParam(blk, "TranslationCartesianOffset"), get_param(blk, "TranslationCartesianOffsetUnits"));
        case "StandardAxis"
            p = axisVec(get_param(blk, "TranslationStandardAxis")) * ...
                toSI(evalParam(blk, "TranslationStandardOffset"), get_param(blk, "TranslationStandardOffsetUnits"));
        case "Cylindrical"
            r  = toSI(evalParam(blk, "TranslationROffset"), get_param(blk, "TranslationROffsetUnits"));
            th = toSI(evalParam(blk, "TranslationThetaOffset"), get_param(blk, "TranslationThetaOffsetUnits"));
            z  = toSI(evalParam(blk, "TranslationZOffset"), get_param(blk, "TranslationZOffsetUnits"));
            p  = [r*cos(th) r*sin(th) z];
        otherwise
            error("translation method '%s' in %s is not supported", get_param(blk, "TranslationMethod"), blk);
    end
    T = [R p(:); 0 0 0 1];
end

function a = axisVec(s)
    % "+X", "-Z", "Y" -> unit vector
    s = char(s);
    a = double(s(end) == 'XYZ');
    if s(1) == '-', a = -a; end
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
