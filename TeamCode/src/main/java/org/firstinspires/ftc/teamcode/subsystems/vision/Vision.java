package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.wrappers.WSubsystem;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/*
 * HEDEF = YAN YANA DİZİLİ 4 TAG'İN ORTASI (atış kutusu tag'lerin ortasının üstünde).
 *   KIRMIZI: 30,31,32,33  ya da  34,35,36,37
 *   MAVİ   : 42,43,44,45  ya da  38,39,40,41
 * tx, ty ve mesafe tek bir tag'in değil, bu grubun ORTASININ değerleridir.
 *
 * ÖNCELİK: grubun 1.+4. ya da 2.+3. tag'i birlikte görünüyorsa (simetrik çift) onların ortası kullanılır;
 * bu kesin ortadır. Yansıma/açı yüzünden diğerleri görünmese de olur. Telemetride "(çift)" yazar.
 * Çift yoksa: tag'ler eşit aralıklı olduğundan tx ≈ a + b*ID doğrusu uydurulur ve grubun ortasının
 * (ör. ID 31.5) açısı tahmin edilir. Tek tag görünüyorsa son bilinen eğim kullanılır. "(tahmin)" yazar.
 *
 * Gruplar setTargetGroups() ile verilir (Red/Blue TeleOp yapar). Hedef listesinde olmayan tag'ler
 * görünse bile onlara hizalanılmaz. Kilit sırasında lockGroup() ile hep aynı grup takip edilir.
 */
@Configurable
public class Vision extends WSubsystem {
    public static double MAX_STALENESS_MS = 100;
    // Limelight robotun ortasında değilse kameranın yeri (cm): sola doğru +, ileri doğru +.
    // Robotun MERKEZİ hedefe çevrilir. Kamera enine ortadaysa LEFT = 0 bırak.
    public static double CAMERA_LEFT_OFFSET_CM = 0.0;
    public static double CAMERA_FORWARD_OFFSET_CM = 0.0;
    // Tag mesafesi okunamazsa (Limelight Full 3D kapalı) kamera düzeltmesi bu mesafe varsayılarak yapılır
    public static double DEFAULT_TARGET_DISTANCE_CM = 150.0;

    public static final String RED_TAG_GROUPS = "30,31,32,33; 34,35,36,37";
    public static final String BLUE_TAG_GROUPS = "42,43,44,45; 38,39,40,41";

    public Limelight3A LL3;
    private int pipeline = 0;

    /** Hedef grubun ortası görünüyor mu */
    public boolean tv = false;
    /** Grubun ortasının ROBOT MERKEZİNE göre yatay açısı (derece, + = sağda) */
    public double tx = 0.0;
    /** Limelight'ın gördüğü ham açı (kamera düzeltmesiz) */
    public double txCamera = 0.0;
    public double ty = 0.0;
    /** Kameradan grubun ortasına mesafe (cm). 0: Limelight 3D veri vermiyor */
    public double distanceCm = 0.0;

    /** 16 Ara: ty'den mesafe (cm) = MESAFE_SABIT + MESAFE_EGIM * ty. Sahada ortalanmış robotla ölçüldü:
     *  ty 1.2 -> 150, ty 1.7 -> 152, ty -1 -> 160, ty -3 -> 170 cm (doğrusal uyum, ±2 cm).
     *  Atış alanımız 140-180 cm; bu aralığın dışında güvenilmez. */
    public static double MESAFE_SABIT = 156.9;
    public static double MESAFE_EGIM = -4.12;

    /** ty'den hesaplanan hedef mesafesi (cm). Tag görünmüyorsa 0. */
    public double tyMesafeCm() {
        return tv ? MESAFE_SABIT + MESAFE_EGIM * ty : 0.0;
    }
    /** Bu döngüde Limelight'tan YENİ bir görüntü geldi mi (aynı kare iki kez işlenmesin). */
    public boolean newFrame = false;
    /** Görüntünün çekildiği an (Control Hub saati, ms). Hedef kilidi gecikmeyi bununla telafi eder. */
    public long captureTimeMs = 0;
    /** true: simetrik çift görüldü, orta kesin. false: orta tahmin. */
    public boolean pairMode = false;
    /** Hedef gruptan görünen tag'ler (ör. "30+33 (çift)") ve Limelight'ın gördüğü TÜM tag'ler */
    public String tagIds = "-";
    public String allTagIds = "-";
    /** Son geçerli ve taze Limelight sonucu (VisionLocalizer tag ölçümü için kullanır). Yoksa null. */
    public LLResult sonSonuc = null;

    /** Bu döngüde görülen TÜM AprilTag ID'leri (grup dışı olanlar dahil). */
    private final Set<Integer> visibleTagIds = new HashSet<>();

    private double lastFrameTimestamp = -1;
    private List<int[]> groups = new ArrayList<>();
    private String groupsText = "";
    private int lockedGroup = -1;
    private int currentGroup = -1;
    private double lastSlope = Double.NaN;

    @Override
    public void init(HardwareMap hardwareMap) {
        LL3 = hardwareMap.get(Limelight3A.class, "limelight");
        LL3.setPollRateHz(100);
        LL3.start();
    }

    public void setPipeline(int pipeline) {
        this.pipeline = pipeline;
        LL3.pipelineSwitch(pipeline);
        clear();
    }

    /** Hedef gruplar, ';' ile ayrılmış: "30,31,32,33; 34,35,36,37". Tag'ler yan yana sırasıyla yazılmalı. */
    public void setTargetGroups(String text) {
        groupsText = text;
        groups = parseGroups(text);
        unlockGroup();
    }

    public String getTargetGroups() { return groupsText; }

    /** Şu an hedeflenen grubu kilitle: tuş bırakılana kadar diğer gruba geçilmesin. */
    public void lockGroup() { lockedGroup = currentGroup; }

    /** Kilidi kaldır: bir sonraki seferde en çok tag'i görünen grup seçilsin. */
    public void unlockGroup() {
        lockedGroup = -1;
        lastSlope = Double.NaN;
    }

    @Override
    public void read() {
        LLResult r = LL3.getLatestResult();
        if (r == null || !r.isValid()
                || r.getStaleness() > MAX_STALENESS_MS
                || r.getPipelineIndex() != pipeline) {
            allTagIds = "-";
            visibleTagIds.clear();
            sonSonuc = null;
            clear();
            return;
        }
        sonSonuc = r;

        List<LLResultTypes.FiducialResult> fiducials = r.getFiducialResults();
        StringBuilder all = new StringBuilder();
        visibleTagIds.clear();
        for (LLResultTypes.FiducialResult f : fiducials) {
            visibleTagIds.add(f.getFiducialId());
            if (all.length() > 0) all.append(',');
            all.append(f.getFiducialId());
        }
        allTagIds = all.length() > 0 ? all.toString() : "-";

        // Hedef grup verilmediyse (yarışma TeleOp'ları / OtonomTemel): Limelight'ın kendi hedefi, ham tx/ty
        if (groups.isEmpty()) {
            tv = true;
            txCamera = r.getTx();
            tx = txCamera;
            ty = r.getTy();
            distanceCm = 0.0;
            pairMode = false;
            tagIds = allTagIds;
            newFrame = r.getTimestamp() != lastFrameTimestamp;
            lastFrameTimestamp = r.getTimestamp();
            captureTimeMs = r.getControlHubTimeStamp()
                    - Math.round(r.getCaptureLatency() + r.getTargetingLatency());
            return;
        }

        // Hedef grup: kilitliyse o, değilse en çok tag'i görünen grup
        List<LLResultTypes.FiducialResult> visible = new ArrayList<>();
        int bestGroup = -1;
        for (int g = 0; g < groups.size(); g++) {
            if (lockedGroup >= 0 && g != lockedGroup) continue;
            List<LLResultTypes.FiducialResult> inGroup = new ArrayList<>();
            for (LLResultTypes.FiducialResult f : fiducials) {
                if (contains(groups.get(g), f.getFiducialId())) inGroup.add(f);
            }
            if (inGroup.size() > visible.size()) {
                visible = inGroup;
                bestGroup = g;
            }
        }
        if (visible.isEmpty()) {
            clear();
            return;
        }
        currentGroup = bestGroup;
        int[] group = groups.get(bestGroup);

        // Görünen tag'lerin ortalamaları ve mesafe
        int n = visible.size();
        double meanId = 0, meanTx = 0, meanTy = 0, distSum = 0;
        int distCount = 0;
        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult t : visible) {
            meanId += (double) t.getFiducialId() / n;
            meanTx += t.getTargetXDegrees() / n;
            meanTy += t.getTargetYDegrees() / n;
            Position p = t.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.CM);
            double d = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (d > 0) { distSum += d; distCount++; }
            if (ids.length() > 0) ids.append('+');
            ids.append(t.getFiducialId());
        }

        // Eğim: ID başına kaç derece (en küçük kareler), en az 2 farklı ID gerekir
        double cov = 0, var = 0;
        for (LLResultTypes.FiducialResult t : visible) {
            double dId = t.getFiducialId() - meanId;
            cov += dId * (t.getTargetXDegrees() - meanTx);
            var += dId * dId;
        }
        if (var > 0) lastSlope = cov / var;

        // Simetrik çift varsa sadece onları kullan (kesin orta), yoksa doğrudan ortayı tahmin et
        List<LLResultTypes.FiducialResult> aimTags = symmetricPairs(visible, group);
        pairMode = !aimTags.isEmpty();
        if (!pairMode) aimTags = visible;
        double aimMeanId = 0, aimMeanTx = 0;
        for (LLResultTypes.FiducialResult t : aimTags) {
            aimMeanId += (double) t.getFiducialId() / aimTags.size();
            aimMeanTx += t.getTargetXDegrees() / aimTags.size();
        }
        double centerId = pairMode ? aimMeanId : average(group);
        double slope = Double.isNaN(lastSlope) ? 0.0 : lastSlope;

        txCamera = aimMeanTx + slope * (centerId - aimMeanId);
        distanceCm = distCount > 0 ? distSum / distCount : 0.0;
        tx = robotCenteredTx(txCamera, distanceCm);
        ty = meanTy;
        tv = true;
        tagIds = ids + (pairMode ? " (çift)" : " (tahmin)");

        newFrame = r.getTimestamp() != lastFrameTimestamp;
        lastFrameTimestamp = r.getTimestamp();
        captureTimeMs = r.getControlHubTimeStamp()
                - Math.round(r.getCaptureLatency() + r.getTargetingLatency());
    }

    /** Kamera robot merkezinde değilse hedefin robot merkezine göre açısı. Offset 0 ise txCam aynen döner. */
    private static double robotCenteredTx(double txCam, double distanceCm) {
        double d = distanceCm > 0 ? distanceCm : DEFAULT_TARGET_DISTANCE_CM;
        double leftAngle = Math.toRadians(-txCam);
        double forward = CAMERA_FORWARD_OFFSET_CM + d * Math.cos(leftAngle);
        double left = CAMERA_LEFT_OFFSET_CM + d * Math.sin(leftAngle);
        return -Math.toDegrees(Math.atan2(left, forward));
    }

    /** Grupta simetrik eşi de görünen tag'ler (1.<->4., 2.<->3.). */
    private static List<LLResultTypes.FiducialResult> symmetricPairs(
            List<LLResultTypes.FiducialResult> visible, int[] group) {
        List<LLResultTypes.FiducialResult> pairs = new ArrayList<>();
        int k = group.length;
        for (int i = 0; i < k / 2; i++) {
            LLResultTypes.FiducialResult a = find(visible, group[i]);
            LLResultTypes.FiducialResult b = find(visible, group[k - 1 - i]);
            if (a != null && b != null) {
                pairs.add(a);
                pairs.add(b);
            }
        }
        return pairs;
    }

    private static List<int[]> parseGroups(String text) {
        List<int[]> parsed = new ArrayList<>();
        for (String groupText : text.split(";")) {
            List<Integer> idList = new ArrayList<>();
            for (String idText : groupText.split(",")) {
                try {
                    idList.add(Integer.parseInt(idText.trim()));
                } catch (NumberFormatException ignored) {
                    // boş ya da hatalı ID'yi atla
                }
            }
            if (!idList.isEmpty()) {
                int[] g = new int[idList.size()];
                for (int i = 0; i < g.length; i++) g[i] = idList.get(i);
                parsed.add(g);
            }
        }
        return parsed;
    }

    private static LLResultTypes.FiducialResult find(List<LLResultTypes.FiducialResult> tags, int id) {
        for (LLResultTypes.FiducialResult t : tags) if (t.getFiducialId() == id) return t;
        return null;
    }

    private static boolean contains(int[] group, int id) {
        for (int g : group) if (g == id) return true;
        return false;
    }

    private static double average(int[] group) {
        double sum = 0;
        for (int g : group) sum += g;
        return sum / group.length;
    }

    /** Verilen ID'lerden en az biri görülüyor mu?  Örnek: vision.seesTag(30, 31, 32, 33) */
    public boolean seesTag(int... ids) {
        for (int id : ids) {
            if (visibleTagIds.contains(id)) return true;
        }
        return false;
    }

    /** 17 Ara: Limelight HERHANGİ bir AprilTag görüyor mu (ID fark etmez)? */
    public boolean seesAnyTag() {
        return !visibleTagIds.isEmpty();
    }

    /** Verilen ID'lerin hepsi aynı anda görülüyor mu? */
    public boolean seesAllTags(int... ids) {
        for (int id : ids) {
            if (!visibleTagIds.contains(id)) return false;
        }
        return ids.length > 0;
    }

    /** Şu an görülen tüm ID'ler (telemetri için). */
    public Set<Integer> getVisibleTagIds() {
        return Collections.unmodifiableSet(visibleTagIds);
    }

    private void clear() {
        tv = false;
        tx = 0.0;
        txCamera = 0.0;
        ty = 0.0;
        distanceCm = 0.0;
        newFrame = false;
        pairMode = false;
        tagIds = "-";
    }

    public void stop() { LL3.stop(); }

    @Override public void periodic() {}
    @Override public void write() {}

    @Override
    public void reset() {
        clear();
        visibleTagIds.clear();
        allTagIds = "-";
        sonSonuc = null;
        unlockGroup();
    }
}
