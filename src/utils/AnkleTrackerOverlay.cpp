#include "AnkleTrackerOverlay.h"

#include "../application_strings.h"
#include "../openvr/ovr_overlay_wrapper.h"
#include "../openvr/ovr_system_wrapper.h"

#include <QColor>
#include <QFont>
#include <QImage>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cctype>
#include <cmath>

namespace advsettings
{
namespace
{
struct Vec3f
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

Vec3f normalize3( Vec3f v )
{
    const float len = std::sqrt( v.x * v.x + v.y * v.y + v.z * v.z );
    if ( len <= 1e-6f )
    {
        return { 0.0f, 0.0f, 1.0f };
    }
    return { v.x / len, v.y / len, v.z / len };
}

Vec3f cross3( Vec3f a, Vec3f b )
{
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

std::string toLowerCopy( std::string s )
{
    std::transform( s.begin(), s.end(), s.begin(), []( unsigned char c ) {
        return static_cast<char>( std::tolower( c ) );
    } );
    return s;
}

std::string getPropString( vr::TrackedDeviceIndex_t idx,
                           vr::ETrackedDeviceProperty prop )
{
    if ( !vr::VRSystem() )
    {
        return {};
    }
    vr::ETrackedPropertyError err = vr::TrackedProp_Success;
    char buf[256] = {};
    const uint32_t len = vr::VRSystem()->GetStringTrackedDeviceProperty(
        idx, prop, buf, static_cast<uint32_t>( sizeof( buf ) ), &err );
    if ( err != vr::TrackedProp_Success || len == 0 )
    {
        return {};
    }
    return std::string( buf );
}

QString formatSteamRoleShort( const std::string& ctrlTypeLower )
{
    if ( ctrlTypeLower.find( "waist" ) != std::string::npos )
    {
        return QStringLiteral( "SteamVR: Waist" );
    }
    if ( ctrlTypeLower.find( "left_foot" ) != std::string::npos )
    {
        return QStringLiteral( "SteamVR: Left Foot" );
    }
    if ( ctrlTypeLower.find( "right_foot" ) != std::string::npos )
    {
        return QStringLiteral( "SteamVR: Right Foot" );
    }
    if ( ctrlTypeLower.find( "chest" ) != std::string::npos )
    {
        return QStringLiteral( "SteamVR: Chest" );
    }
    if ( ctrlTypeLower.find( "left_knee" ) != std::string::npos )
    {
        return QStringLiteral( "SteamVR: L-Knee" );
    }
    if ( ctrlTypeLower.find( "right_knee" ) != std::string::npos )
    {
        return QStringLiteral( "SteamVR: R-Knee" );
    }
    if ( ctrlTypeLower.find( "left_elbow" ) != std::string::npos )
    {
        return QStringLiteral( "SteamVR: L-Elbow" );
    }
    if ( ctrlTypeLower.find( "right_elbow" ) != std::string::npos )
    {
        return QStringLiteral( "SteamVR: R-Elbow" );
    }
    return QStringLiteral( "Generic Tracker" );
}

QImage renderTrackerCard( const QString& badgeText,
                          const QString& steamRoleText,
                          const QString& modelName,
                          const QString& serialText,
                          int batteryPct,
                          bool trackingOk,
                          const QColor& accentColor,
                          bool highlighted )
{
    constexpr int W = 560;
    constexpr int H = 224;
    QImage img( W, H, QImage::Format_ARGB32_Premultiplied );
    img.fill( Qt::transparent );

    QPainter p( &img );
    p.setRenderHint( QPainter::Antialiasing, true );
    p.setRenderHint( QPainter::TextAntialiasing, true );

    // Outer card background
    const QRectF cardRect( 8, 8, W - 16, H - 16 );
    QPainterPath path;
    path.addRoundedRect( cardRect, 20, 20 );

    p.fillPath( path, highlighted ? QColor( 20, 32, 48, 242 ) : QColor( 26, 30, 38, 228 ) );

    QPen borderPen( accentColor, highlighted ? 7.0 : 4.0 );
    p.setPen( borderPen );
    p.drawPath( path );

    // Top accent bar inside header
    QPainterPath headerClip;
    headerClip.addRoundedRect( QRectF( 12, 12, W - 24, 52 ), 14, 14 );
    QColor headerBg = accentColor;
    headerBg.setAlpha( highlighted ? 220 : 155 );
    p.fillPath( headerClip, headerBg );

    // Header text (Badge on left, SteamVR role on right)
    QFont headerFont;
    headerFont.setPixelSize( 25 );
    headerFont.setBold( true );
    p.setFont( headerFont );
    p.setPen( QColor( 255, 255, 255 ) );
    p.drawText( QRectF( 26, 16, 320, 44 ), Qt::AlignVCenter | Qt::AlignLeft, badgeText );

    QFont subHeaderFont;
    subHeaderFont.setPixelSize( 20 );
    subHeaderFont.setBold( false );
    p.setFont( subHeaderFont );
    p.setPen( QColor( 240, 246, 255 ) );
    p.drawText( QRectF( 340, 16, W - 366, 44 ), Qt::AlignVCenter | Qt::AlignRight, steamRoleText );

    // Model name (main focal line)
    QFont modelFont;
    modelFont.setPixelSize( 32 );
    modelFont.setBold( true );
    p.setFont( modelFont );
    p.setPen( QColor( 255, 255, 255 ) );
    const QString elidedModel
        = p.fontMetrics().elidedText( modelName, Qt::ElideRight, W - 56 );
    p.drawText( QRectF( 28, 78, W - 56, 54 ), Qt::AlignVCenter | Qt::AlignLeft, elidedModel );

    // Bottom info row: Serial + Battery + Tracking Status
    QFont metaFont;
    metaFont.setPixelSize( 24 );
    metaFont.setBold( false );
    p.setFont( metaFont );
    p.setPen( QColor( 195, 206, 220 ) );
    p.drawText( QRectF( 28, 144, 280, 44 ), Qt::AlignVCenter | Qt::AlignLeft, serialText );

    QString statusStr = trackingOk ? QStringLiteral( "● 追踪正常" ) : QStringLiteral( "● 追踪丢失" );
    if ( batteryPct >= 0 )
    {
        statusStr = QStringLiteral( "%1%   %2" ).arg( batteryPct ).arg( statusStr );
    }
    p.setPen( trackingOk ? QColor( 86, 232, 152 ) : QColor( 255, 108, 108 ) );
    QFont statusFont;
    statusFont.setPixelSize( 24 );
    statusFont.setBold( true );
    p.setFont( statusFont );
    p.drawText( QRectF( 290, 144, W - 318, 44 ), Qt::AlignVCenter | Qt::AlignRight, statusStr );

    p.end();
    return img;
}

vr::HmdMatrix34_t buildBillboardMatrix( const vr::HmdMatrix34_t& trackerMat,
                                        const vr::HmdMatrix34_t& hmdMat,
                                        float heightOffsetMeters )
{
    const Vec3f pos{
        trackerMat.m[0][3],
        trackerMat.m[1][3] + heightOffsetMeters,
        trackerMat.m[2][3],
    };
    const Vec3f hmdPos{ hmdMat.m[0][3], hmdMat.m[1][3], hmdMat.m[2][3] };

    // OpenVR overlay front face looks along +Z toward viewer (HMD)
    const Vec3f zAxis = normalize3( { hmdPos.x - pos.x, hmdPos.y - pos.y, hmdPos.z - pos.z } );
    Vec3f xAxis;
    if ( std::abs( zAxis.y ) > 0.90f )
    {
        // Looking nearly straight down at feet: align card right with HMD right so it never flips
        const Vec3f hmdRight{ hmdMat.m[0][0], hmdMat.m[1][0], hmdMat.m[2][0] };
        const float proj = hmdRight.x * zAxis.x + hmdRight.y * zAxis.y + hmdRight.z * zAxis.z;
        xAxis = normalize3( { hmdRight.x - proj * zAxis.x,
                              hmdRight.y - proj * zAxis.y,
                              hmdRight.z - proj * zAxis.z } );
    }
    else
    {
        xAxis = normalize3( cross3( { 0.0f, 1.0f, 0.0f }, zAxis ) );
    }
    const Vec3f yAxis = normalize3( cross3( zAxis, xAxis ) );

    vr::HmdMatrix34_t out{};
    out.m[0][0] = xAxis.x;
    out.m[1][0] = xAxis.y;
    out.m[2][0] = xAxis.z;

    out.m[0][1] = yAxis.x;
    out.m[1][1] = yAxis.y;
    out.m[2][1] = yAxis.z;

    out.m[0][2] = zAxis.x;
    out.m[1][2] = zAxis.y;
    out.m[2][2] = zAxis.z;

    out.m[0][3] = pos.x;
    out.m[1][3] = pos.y;
    out.m[2][3] = pos.z;
    return out;
}

} // namespace

AnkleTrackerOverlay::~AnkleTrackerOverlay()
{
    destroyAll();
}

void AnkleTrackerOverlay::setActive( bool visible,
                                     const std::string& pickingSlot,
                                     const std::string& highlightedSerial )
{
    const bool changed = ( visible != m_visible )
                         || ( pickingSlot != m_pickingSlot )
                         || ( highlightedSerial != m_highlightedSerial );
    m_visible = visible;
    m_pickingSlot = pickingSlot;
    m_highlightedSerial = highlightedSerial;

    if ( !m_visible )
    {
        hideAll();
        return;
    }
    if ( changed )
    {
        m_forceTextureRefresh = true;
    }
}

void AnkleTrackerOverlay::ensureOverlay( vr::TrackedDeviceIndex_t idx )
{
    auto& slot = m_overlays[idx];
    if ( slot.handle != vr::k_ulOverlayHandleInvalid || !vr::VROverlay() )
    {
        return;
    }
    const std::string key = std::string( application_strings::applicationKey )
                            + ".stablest.trackerlabel." + std::to_string( idx );
    vr::VROverlayHandle_t h = vr::k_ulOverlayHandleInvalid;
    if ( vr::VROverlay()->CreateOverlay( key.c_str(), key.c_str(), &h )
         == vr::VROverlayError_None )
    {
        slot.handle = h;
        slot.shown = false;
        slot.lastSignature.clear();
        slot.lastWidth = 0.0f;
        vr::VROverlay()->SetOverlayAlpha( h, 0.96f );
    }
}

void AnkleTrackerOverlay::hideAll()
{
    if ( !vr::VROverlay() )
    {
        return;
    }
    for ( auto& slot : m_overlays )
    {
        if ( slot.handle != vr::k_ulOverlayHandleInvalid && slot.shown )
        {
            vr::VROverlay()->HideOverlay( slot.handle );
            slot.shown = false;
        }
    }
}

void AnkleTrackerOverlay::destroyAll()
{
    if ( vr::VROverlay() )
    {
        for ( auto& slot : m_overlays )
        {
            if ( slot.handle != vr::k_ulOverlayHandleInvalid )
            {
                vr::VROverlay()->DestroyOverlay( slot.handle );
                slot.handle = vr::k_ulOverlayHandleInvalid;
                slot.shown = false;
                slot.lastSignature.clear();
            }
        }
    }
    m_visible = false;
}

void AnkleTrackerOverlay::tick( const vr::TrackedDevicePose_t* standingPoses,
                                const std::string& waistSerial,
                                const std::string& leftFootSerial,
                                const std::string& rightFootSerial )
{
    if ( !m_visible || !standingPoses || !vr::VRSystem() || !vr::VROverlay() )
    {
        return;
    }

    const auto& hmdPose = standingPoses[vr::k_unTrackedDeviceIndex_Hmd];
    if ( !hmdPose.bPoseIsValid )
    {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    const bool checkTextures
        = m_forceTextureRefresh || !m_hasTextureCheck
          || std::chrono::duration<double>( now - m_lastTextureCheck ).count() >= 0.4;
    if ( checkTextures )
    {
        m_lastTextureCheck = now;
        m_hasTextureCheck = true;
        m_forceTextureRefresh = false;
    }

    for ( vr::TrackedDeviceIndex_t i = 1; i < vr::k_unMaxTrackedDeviceCount; ++i )
    {
        auto& slot = m_overlays[i];
        const bool connected = vr::VRSystem()->IsTrackedDeviceConnected( i );
        const auto devClass = connected ? vr::VRSystem()->GetTrackedDeviceClass( i )
                                        : vr::TrackedDeviceClass_Invalid;

        std::string serial;
        if ( connected
             && ( devClass == vr::TrackedDeviceClass_GenericTracker
                  || devClass == vr::TrackedDeviceClass_Controller ) )
        {
            serial = getPropString( i, vr::Prop_SerialNumber_String );
        }

        const bool isHighlighted
            = !m_highlightedSerial.empty() && serial == m_highlightedSerial;
        const bool isAssigned = !serial.empty()
                                && ( serial == waistSerial
                                     || serial == leftFootSerial
                                     || serial == rightFootSerial );
        const bool shouldDisplay
            = connected
              && ( devClass == vr::TrackedDeviceClass_GenericTracker
                   || isHighlighted || isAssigned );

        const auto& devPose = standingPoses[i];
        if ( !shouldDisplay || !devPose.bPoseIsValid )
        {
            if ( slot.handle != vr::k_ulOverlayHandleInvalid && slot.shown )
            {
                vr::VROverlay()->HideOverlay( slot.handle );
                slot.shown = false;
            }
            continue;
        }

        ensureOverlay( i );
        if ( slot.handle == vr::k_ulOverlayHandleInvalid )
        {
            continue;
        }

        // Update 3D billboard position every frame so card smoothly faces the user
        const float liftMeters = isHighlighted ? 0.14f : 0.10f;
        const vr::HmdMatrix34_t mat
            = buildBillboardMatrix( devPose.mDeviceToAbsoluteTracking,
                                    hmdPose.mDeviceToAbsoluteTracking,
                                    liftMeters );
        vr::VROverlay()->SetOverlayTransformAbsolute(
            slot.handle, vr::TrackingUniverseStanding, &mat );

        const float targetWidth = isHighlighted ? 0.23f : 0.16f;
        if ( std::abs( slot.lastWidth - targetWidth ) > 1e-4f )
        {
            vr::VROverlay()->SetOverlayWidthInMeters( slot.handle, targetWidth );
            vr::VROverlay()->SetOverlaySortOrder( slot.handle, isHighlighted ? 200u : 100u );
            slot.lastWidth = targetWidth;
        }

        if ( checkTextures || slot.lastSignature.empty() )
        {
            std::string model = getPropString( i, vr::Prop_ModelNumber_String );
            if ( model.empty() )
            {
                model = ovr_system_wrapper::getDeviceName( static_cast<int>( i ) );
            }
            const std::string ctrlType
                = toLowerCopy( getPropString( i, vr::Prop_ControllerType_String ) );

            int batteryPct = -1;
            if ( vr::VRSystem()->GetBoolTrackedDeviceProperty(
                     i, vr::Prop_DeviceProvidesBatteryStatus_Bool ) )
            {
                const float bat = vr::VRSystem()->GetFloatTrackedDeviceProperty(
                    i, vr::Prop_DeviceBatteryPercentage_Float );
                if ( std::isfinite( bat ) )
                {
                    batteryPct = std::clamp( static_cast<int>( std::round( bat * 100.0f ) ), 0, 100 );
                }
            }

            const bool trackingOk
                = devPose.bPoseIsValid
                  && devPose.eTrackingResult == vr::TrackingResult_Running_OK;

            QString badge;
            QColor accent( 100, 116, 139 );

            if ( isHighlighted )
            {
                accent = QColor( 26, 159, 255 );
                if ( m_pickingSlot == "waist" )
                {
                    badge = QStringLiteral( "★ 预览 -> 腰部 Waist" );
                }
                else if ( m_pickingSlot == "left_foot" )
                {
                    badge = QStringLiteral( "★ 预览 -> 左脚 L-Foot" );
                }
                else if ( m_pickingSlot == "right_foot" )
                {
                    badge = QStringLiteral( "★ 预览 -> 右脚 R-Foot" );
                }
                else
                {
                    badge = QStringLiteral( "★ 当前选中预览" );
                }
            }
            else if ( !serial.empty() && serial == waistSerial )
            {
                badge = QStringLiteral( "腰部 · WAIST" );
                accent = QColor( 34, 197, 94 );
            }
            else if ( !serial.empty() && serial == leftFootSerial )
            {
                badge = QStringLiteral( "左脚 · LEFT FOOT" );
                accent = QColor( 245, 158, 11 );
            }
            else if ( !serial.empty() && serial == rightFootSerial )
            {
                badge = QStringLiteral( "右脚 · RIGHT FOOT" );
                accent = QColor( 168, 85, 247 );
            }
            else if ( waistSerial.empty() && ctrlType.find( "waist" ) != std::string::npos )
            {
                badge = QStringLiteral( "自动: 腰部 WAIST" );
                accent = QColor( 34, 197, 94 );
            }
            else if ( leftFootSerial.empty()
                      && ctrlType.find( "left_foot" ) != std::string::npos )
            {
                badge = QStringLiteral( "自动: 左脚 L-FOOT" );
                accent = QColor( 245, 158, 11 );
            }
            else if ( rightFootSerial.empty()
                      && ctrlType.find( "right_foot" ) != std::string::npos )
            {
                badge = QStringLiteral( "自动: 右脚 R-FOOT" );
                accent = QColor( 168, 85, 247 );
            }
            else
            {
                badge = QStringLiteral( "追踪器 / Tracker" );
            }

            const std::string sig = badge.toStdString() + "|" + model + "|" + serial + "|"
                                    + std::to_string( batteryPct ) + "|"
                                    + ( trackingOk ? "1" : "0" ) + "|"
                                    + ( isHighlighted ? "H" : "N" ) + "|" + ctrlType;

            if ( sig != slot.lastSignature )
            {
                slot.lastSignature = sig;
                QImage card = renderTrackerCard(
                    badge,
                    formatSteamRoleShort( ctrlType ),
                    QString::fromStdString( model ),
                    QString::fromStdString( serial ),
                    batteryPct,
                    trackingOk,
                    accent,
                    isHighlighted );
                ovr_overlay_wrapper::setOverlayFromQImage( slot.handle, card );
            }
        }

        if ( !slot.shown )
        {
            vr::VROverlay()->ShowOverlay( slot.handle );
            slot.shown = true;
        }
    }
}

} // namespace advsettings
