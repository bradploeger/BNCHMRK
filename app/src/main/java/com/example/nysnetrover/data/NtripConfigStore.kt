package com.example.nysnetrover.data

import android.content.Context
import androidx.security.crypto.EncryptedSharedPreferences
import androidx.security.crypto.MasterKey
import com.example.nysnetrover.BuildConfig

/**
 * NYSNet NTRIP caster connection configuration.
 *
 * Defaults are populated from `BuildConfig.NYSNET_*`:
 * - In `debug` builds, values come from gitignored `local.properties` (`nysnet.*` keys).
 * - In `release` builds, `username` and `password` always default to empty strings.
 *
 * @property host NYSNet RTN caster hostname (`rtn.dot.ny.gov`).
 * @property port Caster TCP port (`8080` for Network RTK MSM4/VRS, `8082` for Single Site MSM5).
 * @property mountpoint Stream mountpoint (`net_msm_vrs`, `net_msm_imax`, or `near_msm`).
 * @property username NTRIP Basic-Auth username (never logged to exported `.jsonl` files).
 * @property password NTRIP Basic-Auth password (never logged to exported `.jsonl` files).
 * @property sendGga When true, sends periodic NMEA `$GPGGA` sentences required by VRS/NEAR mountpoints.
 */
data class NtripConfig(
    val host: String = BuildConfig.NYSNET_HOST,
    val port: Int = BuildConfig.NYSNET_PORT,
    val mountpoint: String = BuildConfig.NYSNET_MOUNTPOINT,
    val username: String = BuildConfig.NYSNET_USERNAME,
    val password: String = BuildConfig.NYSNET_PASSWORD,
    val sendGga: Boolean = true,
)

/**
 * Persists [NtripConfig] on-device using Android Keystore-backed [EncryptedSharedPreferences].
 *
 * Fallback behavior in [load]:
 * - If a field has never been saved (or was previously saved blank before credentials were added to
 *   `local.properties`), the corresponding `BuildConfig.NYSNET_*` default is returned.
 * - Any non-empty values saved via the UI take precedence over `BuildConfig` defaults.
 */
class NtripConfigStore(context: Context) {
    private val masterKey = MasterKey.Builder(context)
        .setKeyScheme(MasterKey.KeyScheme.AES256_GCM)
        .build()

    private val prefs = EncryptedSharedPreferences.create(
        context,
        "nysnet_secure_prefs",
        masterKey,
        EncryptedSharedPreferences.PrefKeyEncryptionScheme.AES256_SIV,
        EncryptedSharedPreferences.PrefValueEncryptionScheme.AES256_GCM,
    )

    /** Saves trimmed connection parameters and raw password to encrypted storage. */
    fun save(config: NtripConfig) {
        prefs.edit()
            .putString("host", config.host.trim())
            .putInt("port", config.port)
            .putString("mountpoint", config.mountpoint.trim())
            .putString("username", config.username.trim())
            .putString("password", config.password)
            .putBoolean("sendGga", config.sendGga)
            .apply()
    }

    /** Loads saved config, falling back to `BuildConfig.NYSNET_*` whenever stored values are absent/blank. */
    fun load(): NtripConfig = NtripConfig(
        host = prefs.getString("host", null)?.ifBlank { null } ?: BuildConfig.NYSNET_HOST,
        port = prefs.getInt("port", BuildConfig.NYSNET_PORT).takeIf { it > 0 } ?: BuildConfig.NYSNET_PORT,
        mountpoint = prefs.getString("mountpoint", null)?.ifBlank { null } ?: BuildConfig.NYSNET_MOUNTPOINT,
        username = prefs.getString("username", null)?.ifBlank { null } ?: BuildConfig.NYSNET_USERNAME,
        password = prefs.getString("password", null)?.ifEmpty { null } ?: BuildConfig.NYSNET_PASSWORD,
        sendGga = prefs.getBoolean("sendGga", true),
    )
}
