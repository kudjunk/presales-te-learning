"""
TIA Openness API × Python: S7-1500 PLC との連携基礎
PLC データの読み書きと型判定

学習目標: Siemens TIA Portal の COM インターフェースを理解
参考: TIA Portal Openness API Documentation (Siemens)
"""

from typing import Dict, Any, Optional, List, Tuple
import json
from dataclasses import dataclass, asdict
from datetime import datetime


@dataclass
class PLCVariable:
    """PLC 変数を表現"""
    name: str                  # 変数名（例: "var_speed"）
    data_type: str            # データ型（INT, REAL, BOOL など）
    address: str              # アドレス（例: "DB10.DBD0"）
    value: Any                # 現在値
    last_updated: datetime    # 最後の更新時刻
    unit: Optional[str] = None  # 単位（例: "mm/s", "°C"）


class PLCDataBlockReader:
    """
    TIA Openness API を使用して S7-1500 PLC データブロックを読み書き

    実装ノート:
    - TIA Portal が起動されている必要がある
    - S7-1500 プロジェクトが開かれている必要がある
    - Windows COM インターフェース（pywin32）を使用
    """

    def __init__(self, tia_instance: Optional[Any] = None, project_path: Optional[str] = None):
        """
        初期化

        Args:
            tia_instance: TIA Portal COM オブジェクト（オプション）
            project_path: TIA Portal プロジェクトのパス
        """
        self.tia = tia_instance
        self.project = None
        self.project_path = project_path
        self.data_blocks = {}  # DB キャッシュ: {db_number: db_object}
        self.variables = {}    # 変数キャッシュ: {var_name: PLCVariable}

    def connect_to_tia(self) -> bool:
        """
        TIA Portal インスタンスに接続

        Returns:
            接続成功時 True、失敗時 False
        """
        try:
            # Windows COM オブジェクトを取得
            # 注: pywin32 が必要（pip install pywin32）
            try:
                from win32com.client import GetObject
                self.tia = GetObject("TIA.Application")
                print("✓ TIA Portal に接続しました")
                return True
            except ImportError:
                print("⚠ pywin32 がインストールされていません")
                print("  pip install pywin32 を実行してください")
                return False
            except Exception as e:
                print(f"✗ TIA Portal に接続できません: {e}")
                return False
        except Exception as e:
            print(f"✗ 予期しないエラー: {e}")
            return False

    def open_project(self, project_path: str) -> bool:
        """
        TIA Portal プロジェクトを開く

        Args:
            project_path: プロジェクトファイルのパス（例: C:\\TIA_Projects\\MyProject.ap19）

        Returns:
            成功時 True、失敗時 False
        """
        try:
            if not self.tia:
                print("✗ TIA Portal に接続されていません")
                return False

            self.project = self.tia.Projects.Open(project_path)
            self.project_path = project_path
            print(f"✓ プロジェクトを開きました: {project_path}")
            return True
        except Exception as e:
            print(f"✗ プロジェクトを開けません: {e}")
            return False

    def get_data_block(self, db_number: int) -> Optional[Any]:
        """
        データブロックを取得（キャッシュ対応）

        Args:
            db_number: DBの番号（例: 10）

        Returns:
            DB オブジェクト、またはキャッシュがなければ None
        """
        try:
            if db_number in self.data_blocks:
                return self.data_blocks[db_number]

            if not self.project:
                print("✗ プロジェクトが開かれていません")
                return None

            # DB10 を検索（簡略化されたアクセス）
            db_name = f"DB{db_number}"
            db = self.project.Find(db_name)

            if db:
                self.data_blocks[db_number] = db
                print(f"✓ {db_name} を取得しました")
                return db
            else:
                print(f"✗ {db_name} が見つかりません")
                return None

        except Exception as e:
            print(f"✗ データブロック取得エラー: {e}")
            return None

    def read_variable(self, db_number: int, var_name: str, data_type: str) -> Tuple[bool, Any]:
        """
        PLC 変数を読み取る

        注: 実装のシミュレーション版
        実際の運用時は、OPC-UA または PROFINET 経由でリアルタイムデータを取得

        Args:
            db_number: DB番号
            var_name: 変数名（例: "var_speed"）
            data_type: データ型（INT, REAL, BOOL など）

        Returns:
            (成功フラグ, 値)
        """
        try:
            db = self.get_data_block(db_number)
            if not db:
                return (False, None)

            # 実際の実装では、COM インターフェース経由で値を取得
            # db.Symbols[var_name].Value などで取得可能
            # ここはシミュレーション版

            print(f"  読取: DB{db_number}.{var_name} ({data_type})")

            # ダミー値を返す（デモ用）
            dummy_values = {
                "INT": 100,
                "REAL": 3.14,
                "BOOL": True,
                "STRING": "test"
            }

            value = dummy_values.get(data_type, None)

            if value is not None:
                self.variables[var_name] = PLCVariable(
                    name=var_name,
                    data_type=data_type,
                    address=f"DB{db_number}",
                    value=value,
                    last_updated=datetime.now()
                )
                print(f"  ✓ 値取得: {var_name} = {value}")
                return (True, value)
            else:
                print(f"  ✗ 不明なデータ型: {data_type}")
                return (False, None)

        except Exception as e:
            print(f"  ✗ 読取エラー: {e}")
            return (False, None)

    def write_variable(self, db_number: int, var_name: str, data_type: str, value: Any) -> bool:
        """
        PLC 変数に書き込む

        Args:
            db_number: DB番号
            var_name: 変数名
            data_type: データ型
            value: 書き込む値

        Returns:
            成功時 True、失敗時 False
        """
        try:
            db = self.get_data_block(db_number)
            if not db:
                return False

            # 型チェック
            if not self._validate_value_type(data_type, value):
                print(f"  ✗ 型不一致: {var_name} は {data_type} ですが、{type(value)} が渡されました")
                return False

            # 実際の実装では、COM インターフェース経由で値を設定
            # db.Symbols[var_name].Value = value

            print(f"  ✓ 書込: DB{db_number}.{var_name} = {value}")

            # キャッシュを更新
            if var_name in self.variables:
                self.variables[var_name].value = value
                self.variables[var_name].last_updated = datetime.now()

            return True

        except Exception as e:
            print(f"  ✗ 書込エラー: {e}")
            return False

    def _validate_value_type(self, data_type: str, value: Any) -> bool:
        """値のデータ型をチェック"""
        type_map = {
            "INT": int,
            "REAL": (int, float),
            "BOOL": bool,
            "STRING": str,
        }

        expected_type = type_map.get(data_type)
        if expected_type is None:
            return False

        return isinstance(value, expected_type)

    def list_variables(self) -> Dict[str, PLCVariable]:
        """
        キャッシュされている全変数を返す

        Returns:
            {変数名: PLCVariable} の辞書
        """
        return self.variables

    def export_variables_to_json(self, filepath: str) -> bool:
        """
        現在のキャッシュ変数を JSON に保存

        Args:
            filepath: 保存先パス

        Returns:
            成功時 True
        """
        try:
            data = {
                "timestamp": datetime.now().isoformat(),
                "variables": {
                    name: {
                        **asdict(var),
                        "last_updated": var.last_updated.isoformat()
                    }
                    for name, var in self.variables.items()
                }
            }

            with open(filepath, "w") as f:
                json.dump(data, f, indent=2, ensure_ascii=False)

            print(f"✓ 変数を保存しました: {filepath}")
            return True

        except Exception as e:
            print(f"✗ JSON 保存エラー: {e}")
            return False


def demo_simulation():
    """
    デモ: TIA Openness を使わずに基本的な操作を示す

    実環境では TIA Portal が起動している必要があります
    """
    print("\n" + "=" * 70)
    print("TIA Openness API - Basic PLC Read/Write Demo")
    print("=" * 70)

    # 1. Reader インスタンスを作成
    print("\n【Step 1】Reader を初期化")
    reader = PLCDataBlockReader()

    # 2. TIA Portal に接続（デモではスキップ）
    print("\n【Step 2】TIA Portal に接続")
    print("  注: このデモは TIA Portal が起動していないため、")
    print("      シミュレーション値を使用します")

    # 3. 変数を読み取る（シミュレーション）
    print("\n【Step 3】DB10 から変数を読み取る")
    variables_to_read = [
        (10, "var_speed", "INT"),
        (10, "var_temperature", "REAL"),
        (10, "var_alarm", "BOOL"),
    ]

    for db, var_name, data_type in variables_to_read:
        success, value = reader.read_variable(db, var_name, data_type)

    # 4. 変数に書き込む（シミュレーション）
    print("\n【Step 4】DB10 に変数を書き込む")
    write_operations = [
        (10, "var_speed", "INT", 250),
        (10, "var_temperature", "REAL", 45.5),
        (10, "var_alarm", "BOOL", False),
    ]

    for db, var_name, data_type, value in write_operations:
        reader.write_variable(db, var_name, data_type, value)

    # 5. キャッシュを表示
    print("\n【Step 5】現在のキャッシュ変数")
    variables = reader.list_variables()
    print(f"管理中の変数数: {len(variables)}")
    for var_name, var in variables.items():
        print(f"  {var_name}: {var.value} ({var.data_type})")

    # 6. JSON にエクスポート
    print("\n【Step 6】変数を JSON で保存")
    reader.export_variables_to_json("plc_variables.json")

    print("\n【Learning Insights】")
    print("-" * 70)
    print("""
    1. TIA Openness API とは:
       - Siemens TIA Portal の COM インターフェース
       - Python, C#, VB などから PLC データにアクセス可能
       - TIA Portal 起動時のみ利用可能（オンライン・オフライン両対応）

    2. データ型の重要性:
       - INT: 整数（1-65535）
       - REAL: 浮動小数点（温度、速度など）
       - BOOL: 論理値（アラーム、状態フラグ）
       - STRING: 文字列

    3. 実運用での接続方法:
       - OPC-UA: より汎用性の高い方法（複数ベンダー対応）
       - PROFINET: リアルタイムデータ（イーサネット）
       - TIA Openness: 設計・オフライン用

    4. Digital Twin への応用:
       - PLC DB から読込 → VC シミュレーションに反映
       - VC シミュレーション結果 → PLC DB に書込
       - リアルタイム同期で Reality Gap を最小化
    """)


if __name__ == "__main__":
    demo_simulation()
